/**
 *******************************************************************************
 * @file  sim/sim_main.c
 * @brief HOST-ONLY simulator: feeds synthetic NEC infrared edge events into
 *        the REAL bsp_ir.c decoder and checks that bsp_relay.c drives the
 *        relay pins correctly. This is the host `main()`, NOT the embedded one.
 *******************************************************************************
 */
#include "main.h"
#include "bsp_ir.h"
#include "bsp_relay.h"
#include <stdio.h>

/*******************************************************************************
 * Shared mock state (defined in sim_hal.c)
 ******************************************************************************/
extern uint16_t   g_pinState[8];
extern func_ptr_t g_irqCallback;
extern uint32_t   g_cyclesPerUs;

/*******************************************************************************
 * NEC timing (microseconds) — must fall inside the decoder's tolerance bands.
 ******************************************************************************/
#define NEC_LEADER_MARK_US      9000U
#define NEC_LEADER_SPACE_US     4500U
#define NEC_REPEAT_SPACE_US     2250U
#define NEC_BIT_MARK_US         562U
#define NEC_BIT_SPACE_0_US      562U
#define NEC_BIT_SPACE_1_US      1687U
#define NEC_STOP_MARK_US        562U

#define IR_PIN_PORT             GPIO_PORT_B
#define IR_PIN_MASK             GPIO_PIN_08

#define STEP_US                 1000U     /* 1 ms main-loop tick            */
#define PULSE_TOLERANCE_US      15000U    /* ±15 ms around RELAY_PULSE_MS   */

/*******************************************************************************
 * Simulated edge schedule
 ******************************************************************************/
typedef struct {
    uint32_t t_us;
    uint8_t  level;   /* pin level AFTER this transition (0=LOW mark, 1=HIGH space) */
} ir_edge_t;

static ir_edge_t g_edges[80];
static uint32_t  g_edgeCnt = 0U;

static uint32_t g_simNow = 0U;   /* running simulated time (us) */

static int g_passCnt = 0;
static int g_failCnt = 0;

/*******************************************************************************
 * Helpers
 ******************************************************************************/
static void set_time_us(uint32_t us)
{
    g_simNow = us;
    DWT->CYCCNT = us * g_cyclesPerUs;
}

static void set_ir_pin(uint8_t level)
{
    if (level) {
        g_pinState[IR_PIN_PORT] |= IR_PIN_MASK;
    } else {
        g_pinState[IR_PIN_PORT] &= (uint16_t)~IR_PIN_MASK;
    }
}

static int pa3(void) { return (g_pinState[GPIO_PORT_A] & GPIO_PIN_03) ? 1 : 0; }
static int pa4(void) { return (g_pinState[GPIO_PORT_A] & GPIO_PIN_04) ? 1 : 0; }
static int pb5(void) { return (g_pinState[GPIO_PORT_B] & GPIO_PIN_05) ? 1 : 0; }
static int pb6(void) { return (g_pinState[GPIO_PORT_B] & GPIO_PIN_06) ? 1 : 0; }

/**
 * @brief  Replicates the body of the embedded main() loop (main.c).
 *         Kept identical so the dispatch path is exercised.
 */
static void loop_dispatch(void)
{
    uint16_t u16Addr = 0U;
    uint16_t u16Cmd  = 0U;

    if (IR_GetFrame(&u16Addr, &u16Cmd)) {
        if (u16Addr == IR_NEC_ADDR) {
            if (u16Cmd == IR_NEC_CMD_OPEN) {
                Relay_Open();
            } else if (u16Cmd == IR_NEC_CMD_CLOSE) {
                Relay_Close();
            }
        }
    }
    Relay_Tick();
}

/*******************************************************************************
 * NEC signal builders
 ******************************************************************************/
/* Push one edge onto the schedule. */
static void push_edge(uint32_t t_us, uint8_t level)
{
    g_edges[g_edgeCnt].t_us  = t_us;
    g_edges[g_edgeCnt].level = level;
    g_edgeCnt++;
}

/**
 * @brief  Build the edge schedule for one full NEC frame.
 * @param  t0_us: start time
 * @param  addr:  address byte (8-bit)
 * @param  cmd:   command byte (8-bit)
 * @retval end time (us)
 */
static uint32_t build_nec_frame(uint32_t t0_us, uint8_t addr, uint8_t cmd)
{
    uint32_t t = t0_us;
    uint8_t  bytes[4] = { addr, (uint8_t)~addr, cmd, (uint8_t)~cmd };

    g_edgeCnt = 0U;

    /* Leader: 9ms mark (LOW) + 4.5ms space (HIGH) */
    push_edge(t, 0);                 /* falling -> start leader mark   */
    t += NEC_LEADER_MARK_US;
    push_edge(t, 1);                 /* rising  -> leader space        */
    t += NEC_LEADER_SPACE_US;

    /* 32 bits, each byte LSB first; bit=1 -> long space */
    for (uint32_t b = 0U; b < 4U; b++) {
        for (uint32_t i = 0U; i < 8U; i++) {
            uint8_t bit = (uint8_t)((bytes[b] >> i) & 1U);
            push_edge(t, 0);         /* falling -> bit mark start       */
            t += NEC_BIT_MARK_US;
            push_edge(t, 1);         /* rising  -> bit space start      */
            t += bit ? NEC_BIT_SPACE_1_US : NEC_BIT_SPACE_0_US;
        }
    }

    /* Stop mark */
    push_edge(t, 0);                 /* falling -> stop mark (=bit31 space end, frame done) */
    t += NEC_STOP_MARK_US;
    push_edge(t, 1);                 /* rising  -> idle HIGH            */
    t += 1000U;

    return t;
}

/**
 * @brief  Build the edge schedule for one NEC repeat code.
 */
static uint32_t build_nec_repeat(uint32_t t0_us)
{
    uint32_t t = t0_us;
    g_edgeCnt = 0U;
    push_edge(t, 0);                 /* leader mark start */
    t += NEC_LEADER_MARK_US;
    push_edge(t, 1);                 /* leader mark end   */
    t += NEC_REPEAT_SPACE_US;
    push_edge(t, 0);                 /* repeat space end  */
    t += NEC_STOP_MARK_US;
    push_edge(t, 1);                 /* idle HIGH         */
    t += 1000U;
    return t;
}

/*******************************************************************************
 * Test runner
 ******************************************************************************/
typedef struct {
    const char *name;
    uint8_t  addr;
    uint8_t  cmd;
    int      is_repeat;
    int      expect_open;    /* OPEN  => PA3 & PB6 pulse together */
    int      expect_close;   /* CLOSE => PA4 & PB5 pulse together */
} test_case_t;

/* Per-pin trace: first rising edge (on_t) and first falling edge after (off_t). */
typedef struct {
    int      ever_high;
    int      off_recorded;
    uint32_t on_t;
    uint32_t off_t;
} pin_trace_t;

static void trace_pin(int high, pin_trace_t *tr, uint32_t now)
{
    if (high) {
        if (!tr->ever_high) { tr->on_t = now; tr->ever_high = 1; }
    } else {
        if (tr->ever_high && !tr->off_recorded) { tr->off_t = now; tr->off_recorded = 1; }
    }
}

static void run_test(const test_case_t *tc)
{
    uint32_t t_start = g_simNow;
    uint32_t t_end;
    uint32_t window_us = 500000U;   /* 500 ms observation window */

    if (tc->is_repeat) {
        t_end = build_nec_repeat(t_start);
    } else {
        t_end = build_nec_frame(t_start, tc->addr, tc->cmd);
    }
    if (t_end < t_start + window_us) {
        t_end = t_start + window_us;
    }

    pin_trace_t tr_pa3 = {0,0,0,0}, tr_pa4 = {0,0,0,0};
    pin_trace_t tr_pb5 = {0,0,0,0}, tr_pb6 = {0,0,0,0};
    int illegal_u5 = 0;   /* PA3 & PA4 both high (U5 INA=INB=1) */
    int illegal_u6 = 0;   /* PB6 & PB5 both high (U6 INA=INB=1) */

    uint32_t ei = 0U;
    for (uint32_t t = t_start; t < t_end; t += STEP_US) {
        /* Fire every edge with time <= t (use exact edge time for DWT). */
        while (ei < g_edgeCnt && g_edges[ei].t_us <= t) {
            set_time_us(g_edges[ei].t_us);
            set_ir_pin(g_edges[ei].level);
            if (g_irqCallback != (func_ptr_t)0) {
                g_irqCallback();
            }
            ei++;
        }

        /* Main-loop tick at this ms. */
        set_time_us(t);
        loop_dispatch();

        /* Sample relay outputs */
        trace_pin(pa3(), &tr_pa3, t);
        trace_pin(pa4(), &tr_pa4, t);
        trace_pin(pb5(), &tr_pb5, t);
        trace_pin(pb6(), &tr_pb6, t);
        if (pa3() && pa4()) { illegal_u5 = 1; }
        if (pb6() && pb5()) { illegal_u6 = 1; }
    }

    /* ---- Report ---- */
    printf("\n=== %s (addr=0x%02X cmd=0x%02X%s) ===\n",
           tc->name, tc->addr, tc->cmd, tc->is_repeat ? " REPEAT" : "");
    printf("  PA3 HIGH:%d  PA4 HIGH:%d  PB6 HIGH:%d  PB5 HIGH:%d\n",
           tr_pa3.ever_high, tr_pa4.ever_high, tr_pb6.ever_high, tr_pb5.ever_high);

    int ok = 1;
    if (tc->expect_open) {
        /* OPEN: PA3 & PB6 pulse; PA4 & PB5 must stay low */
        uint32_t target = (uint32_t)RELAY_PULSE_MS * 1000U;
        if (!tr_pa3.ever_high || !tr_pb6.ever_high) {
            printf("  FAIL: OPEN expects PA3 & PB6 to pulse\n"); ok = 0;
        } else if (!tr_pa3.off_recorded) {
            printf("  FAIL: PA3 turned on but never turned off\n"); ok = 0;
        } else {
            uint32_t dur = tr_pa3.off_t - tr_pa3.on_t;
            printf("  PA3 pulse: on@%uus off@%uus duration=%uus (target %uus)\n",
                   tr_pa3.on_t, tr_pa3.off_t, dur, target);
            if (dur < target - PULSE_TOLERANCE_US || dur > target + PULSE_TOLERANCE_US) {
                printf("  FAIL: pulse duration out of tolerance\n"); ok = 0;
            }
        }
        if (tr_pa4.ever_high) { printf("  FAIL: PA4 pulsed during OPEN\n"); ok = 0; }
        if (tr_pb5.ever_high) { printf("  FAIL: PB5 pulsed during OPEN\n"); ok = 0; }
    } else if (tc->expect_close) {
        /* CLOSE: PA4 & PB5 pulse; PA3 & PB6 must stay low */
        uint32_t target = (uint32_t)RELAY_PULSE_MS * 1000U;
        if (!tr_pa4.ever_high || !tr_pb5.ever_high) {
            printf("  FAIL: CLOSE expects PA4 & PB5 to pulse\n"); ok = 0;
        } else if (!tr_pa4.off_recorded) {
            printf("  FAIL: PA4 turned on but never turned off\n"); ok = 0;
        } else {
            uint32_t dur = tr_pa4.off_t - tr_pa4.on_t;
            printf("  PA4 pulse: on@%uus off@%uus duration=%uus (target %uus)\n",
                   tr_pa4.on_t, tr_pa4.off_t, dur, target);
            if (dur < target - PULSE_TOLERANCE_US || dur > target + PULSE_TOLERANCE_US) {
                printf("  FAIL: pulse duration out of tolerance\n"); ok = 0;
            }
        }
        if (tr_pa3.ever_high) { printf("  FAIL: PA3 pulsed during CLOSE\n"); ok = 0; }
        if (tr_pb6.ever_high) { printf("  FAIL: PB6 pulsed during CLOSE\n"); ok = 0; }
    } else {
        /* Expect NO trigger */
        if (tr_pa3.ever_high || tr_pa4.ever_high || tr_pb5.ever_high || tr_pb6.ever_high) {
            printf("  FAIL: expected no relay activity, but a pin pulsed\n"); ok = 0;
        } else {
            printf("  OK: no relay activity (as expected)\n");
        }
    }
    if (illegal_u5) { printf("  FAIL: U5 INA&INB both high (interlock broken)\n"); ok = 0; }
    if (illegal_u6) { printf("  FAIL: U6 INA&INB both high (interlock broken)\n"); ok = 0; }

    printf("  -> %s\n", ok ? "PASS" : "FAIL");
    if (ok) { g_passCnt++; } else { g_failCnt++; }

    /* Advance global time past this window plus a gap. */
    g_simNow = t_end + 10000U;
}

/*******************************************************************************
 * Host entry point
 ******************************************************************************/
int main(void)
{
    SystemCoreClockUpdate();          /* SystemCoreClock = 200 MHz       */
    Relay_Init();
    IR_Init();

    printf("==== NEC IR -> Relay simulator ====\n");
    printf("SystemCoreClock=%u  cycles/us=%u  RELAY_PULSE_MS=%u\n",
           SystemCoreClock, g_cyclesPerUs, (uint32_t)RELAY_PULSE_MS);
    printf("IR callback registered: %s\n",
           g_irqCallback ? "yes" : "NO (IR_Init did not register!)");

    /* Idle the IR pin high (receiver idle). */
    set_ir_pin(1);
    set_time_us(0);

    static const test_case_t tests[] = {
        { "BTN1 OPEN",         0xFF, 0x45, 0, 1, 0 },
        { "BTN2 CLOSE",        0xFF, 0x46, 0, 0, 1 },
        { "WRONG ADDR 0x10",   0x10, 0x45, 0, 0, 0 }, /* addr field 0x10EF != 0xFF00 */
        { "WRONG CMD 0x00",    0xFF, 0x00, 0, 0, 0 }, /* cmd field 0x00FF, no match   */
        { "REPEAT CODE",       0x00, 0x00, 1, 0, 0 },
    };

    for (uint32_t i = 0U; i < sizeof(tests)/sizeof(tests[0]); i++) {
        run_test(&tests[i]);
    }

    printf("\n==== Summary: %d passed, %d failed ====\n", g_passCnt, g_failCnt);
    return (g_failCnt == 0) ? 0 : 1;
}
