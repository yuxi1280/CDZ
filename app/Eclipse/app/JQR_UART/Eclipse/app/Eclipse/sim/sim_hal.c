/**
 *******************************************************************************
 * @file  sim/sim_hal.c
 * @brief HOST-ONLY mock HAL implementation + shared simulator state.
 *******************************************************************************
 */
#include "main.h"

/*******************************************************************************
 * Global state
 ******************************************************************************/
static DWT_Type      s_Dwt;
static CoreDebug_Type s_CoreDebug;
DWT_Type       *DWT       = &s_Dwt;
CoreDebug_Type *CoreDebug = &s_CoreDebug;

uint32_t SystemCoreClock = 0U;

/* Pin state: one 16-bit mask per port. PB8 (IR input) and the relay pins
 * (PA3/PA4, PB5/PB6) all live here so the code-under-test and the simulator
 * share a single source of truth. */
uint16_t g_pinState[8] = {0};

/* Interrupt callback registered by IR_Init (the EXINT8 handler). */
func_ptr_t g_irqCallback = (void(*)(void))0;

/* Cycles per microsecond (200 at 200 MHz). */
uint32_t g_cyclesPerUs = 200U;

/* PRIMASK simulation. */
static uint32_t s_primask = 0U;

/*******************************************************************************
 * HAL mock implementations
 ******************************************************************************/
void SystemCoreClockUpdate(void)
{
    /* The simulator always runs at 200 MHz. */
    SystemCoreClock = 200000000UL;
    g_cyclesPerUs   = SystemCoreClock / 1000000UL;
}

en_pin_state_t GPIO_ReadInputPins(uint8_t u8Port, uint16_t u16Pin)
{
    return (g_pinState[u8Port] & u16Pin) ? PIN_SET : PIN_RESET;
}

void GPIO_SetPins(uint8_t u8Port, uint16_t u16Pin)
{
    g_pinState[u8Port] |= u16Pin;
}

void GPIO_ResetPins(uint8_t u8Port, uint16_t u16Pin)
{
    g_pinState[u8Port] &= (uint16_t)~u16Pin;
}

int32_t EXTINT_StructInit(stc_extint_init_t *pstcExtIntInit)
{
    if (pstcExtIntInit == (void*)0) { return -1; }
    pstcExtIntInit->u32Filter      = EXTINT_FILTER_OFF;
    pstcExtIntInit->u32FilterClock = EXTINT_FCLK_DIV1;
    pstcExtIntInit->u32Edge        = EXTINT_TRIG_FALLING;
    return 0;
}

int32_t EXTINT_Init(uint32_t u32Ch, const stc_extint_init_t *pstcExtIntInit)
{
    (void)u32Ch; (void)pstcExtIntInit;
    return 0;
}

void EXTINT_ClearExtIntStatus(uint32_t u32ExtIntCh)
{
    (void)u32ExtIntCh;
}

int32_t INTC_IrqSignIn(const stc_irq_signin_config_t *pstcIrqSignConfig)
{
    if (pstcIrqSignConfig == (void*)0) { return -1; }
    /* Capture the callback so the simulator can fire it on each edge. */
    g_irqCallback = pstcIrqSignConfig->pfnCallback;
    return 0;
}

void NVIC_ClearPendingIRQ(IRQn_Type enIRQn) { (void)enIRQn; }
void NVIC_SetPriority(IRQn_Type enIRQn, uint32_t u32Priority) { (void)enIRQn; (void)u32Priority; }
void NVIC_EnableIRQ(IRQn_Type enIRQn) { (void)enIRQn; }

uint32_t __get_PRIMASK(void)      { return s_primask; }
void     __set_PRIMASK(uint32_t m){ s_primask = m; }
void     __disable_irq(void)      { s_primask = 1U; }
void     __enable_irq(void)       { s_primask = 0U; }
