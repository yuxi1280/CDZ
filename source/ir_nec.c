/**
 *******************************************************************************
 * @file  ir_nec.c
 * @brief NEC 红外接收（PB8，EXINT8 双沿中断 + DWT 测宽）。
 *
 * 方案与从机 app\cdz_ir_tran\source\bsp_ir.c 一致（同一颗 HC32F460、同一个
 * DYWH-IRM-3638J16 接收头、同一个 PB8 引脚，已验证可用）：
 *   - PB8 数字输入并置 PCR.INTE，路由到 EIRQ8 边沿检测器；
 *   - EXTINT8 双沿触发，INT_SRC_PORT_EIRQ8 -> INT008；
 *   - DWT 周期计数器测量各段宽度（1us）。
 *
 * 与从机的区别：本机只接收、不回发，且每帧记录完成时刻（DWT 计数），
 * 供上层排除“本机发射时接收头自拾取”的帧。
 *******************************************************************************
 */
/*******************************************************************************
 * 包含文件
 ******************************************************************************/
#include "ir_nec.h"
#include "main.h"
#include <stddef.h>

/*******************************************************************************
 * 本地类型定义
 ******************************************************************************/
typedef enum {
    IR_STATE_IDLE = 0,      /* 等待 leader mark 起始下降沿        */
    IR_STATE_LEADER_MARK,   /* 测量 9ms leader mark（引脚为低）   */
    IR_STATE_LEADER_SPACE,  /* 测量 4.5ms leader space（引脚为高）*/
    IR_STATE_BIT,           /* 解码 32 位数据                     */
} ir_state_t;

/*******************************************************************************
 * 本地预处理符号/宏 ('#define')
 ******************************************************************************/
/* NEC 时序阈值（微秒，与从机 bsp_ir.c 一致） */
#define NEC_LEADER_MARK_MIN_US       (7000U)
#define NEC_LEADER_MARK_MAX_US      (11000U)
#define NEC_LEADER_SPACE_MIN_US      (3500U)
#define NEC_LEADER_SPACE_MAX_US      (5500U)
#define NEC_REPEAT_SPACE_MIN_US      (1800U)
#define NEC_REPEAT_SPACE_MAX_US      (2800U)
#define NEC_BIT_MARK_MIN_US           (250U)
#define NEC_BIT_MARK_MAX_US          (1200U)
#define NEC_BIT_SPACE_MIN_US          (200U)
#define NEC_BIT_SPACE_THR_US         (1100U)
#define NEC_BIT_SPACE_MAX_US         (2300U)
#define NEC_FRAME_TIMEOUT_US        (15000U)
#define NEC_BIT_NUM                    (32U)

/*******************************************************************************
 * 本地变量定义 ('static')
 ******************************************************************************/
static uint32_t s_u32CyclesPerUs;
static volatile ir_state_t s_enState;
static volatile uint32_t s_u32LastCycles;
static volatile uint32_t s_u32BitCnt;
static volatile uint32_t s_u32Shift;
static volatile uint8_t s_u8FrameReady;
static volatile uint8_t s_u8FrameAddr;
static volatile uint8_t s_u8FrameCmd;
static volatile uint32_t s_u32FrameCycles;
/* 诊断：EXINT8 中断进入总次数 */
static volatile uint32_t s_u32EdgeCount;
/* 诊断：最近一次解码尝试的引导码宽度与已解位数 */
static volatile uint16_t s_u16DbgMarkUs;
static volatile uint16_t s_u16DbgSpaceUs;
static volatile uint8_t s_u8DbgBits;
/* 诊断：Flush 之后是否已记录过第一次失败（只记第一次） */
static volatile uint8_t s_u8DbgFirst;
/* 诊断：最近一个解满 32 位的原始 addr/cmd 与校验结果 */
static volatile uint8_t s_u8LastAddr;
static volatile uint8_t s_u8LastCmd;
static volatile uint8_t s_u8LastOk;

/*******************************************************************************
 * 本地函数实现
 ******************************************************************************/
/* EXINT8 回调：PB8 每个边沿进入一次，实现 NEC 解码状态机。 */
static void IrNec_RxCallback(void)
{
    uint32_t u32Now = DWT->CYCCNT;
    uint32_t u32Elapsed;
    en_pin_state_t enPin;

    EXTINT_ClearExtIntStatus(EXTINT_CH08);

    s_u32EdgeCount++;

    /* 接收头为低有效：空闲/space = 高，mark = 低。 */
    enPin = GPIO_ReadInputPins(GPIO_PORT_B, GPIO_PIN_08);

    if (s_enState == IR_STATE_IDLE) {
        if (enPin == PIN_RESET) {
            s_u32LastCycles = u32Now;
            s_u32BitCnt     = 0U;
            s_u32Shift      = 0U;
            s_enState       = IR_STATE_LEADER_MARK;
        }
        return;
    }

    u32Elapsed = (u32Now - s_u32LastCycles) / s_u32CyclesPerUs;

    if (u32Elapsed > NEC_FRAME_TIMEOUT_US) {
        s_enState = IR_STATE_IDLE;
        return;
    }

    switch (s_enState) {
    case IR_STATE_LEADER_MARK:
        if ((enPin == PIN_SET) &&
            (u32Elapsed >= NEC_LEADER_MARK_MIN_US) &&
            (u32Elapsed <= NEC_LEADER_MARK_MAX_US)) {
            s_u32LastCycles = u32Now;
            s_enState       = IR_STATE_LEADER_SPACE;
        } else {
            if (s_u8DbgFirst == 0U) {
                s_u16DbgMarkUs = (u32Elapsed > 0xFFFFU) ? 0xFFFFU : (uint16_t)u32Elapsed;
                s_u8DbgFirst = 1U;
            }
            s_enState = IR_STATE_IDLE;
        }
        break;

    case IR_STATE_LEADER_SPACE:
        if (enPin == PIN_RESET) {
            if ((u32Elapsed >= NEC_LEADER_SPACE_MIN_US) &&
                (u32Elapsed <= NEC_LEADER_SPACE_MAX_US)) {
                s_u32LastCycles = u32Now;
                s_u32BitCnt     = 0U;
                s_u32Shift      = 0U;
                s_enState       = IR_STATE_BIT;
            } else {
                /* 重复码或无效间隔：丢弃。 */
                if (s_u8DbgFirst == 0U) {
                    s_u16DbgSpaceUs = (u32Elapsed > 0xFFFFU) ? 0xFFFFU : (uint16_t)u32Elapsed;
                    s_u8DbgFirst = 1U;
                }
                s_enState = IR_STATE_IDLE;
            }
        } else {
            s_enState = IR_STATE_IDLE;
        }
        break;

    case IR_STATE_BIT:
    default:
        if (enPin == PIN_SET) {
            /* 上升沿结束一个 bit mark（~560us）。 */
            if ((u32Elapsed >= NEC_BIT_MARK_MIN_US) &&
                (u32Elapsed <= NEC_BIT_MARK_MAX_US)) {
                s_u32LastCycles = u32Now;
            } else {
                s_enState = IR_STATE_IDLE;
            }
        } else {
            /* 下降沿结束一个 bit space -> 判定该位的值。 */
            uint32_t u32Bit;

            if ((u32Elapsed >= NEC_BIT_SPACE_MIN_US) &&
                (u32Elapsed < NEC_BIT_SPACE_THR_US)) {
                u32Bit = 0UL;
            } else if ((u32Elapsed >= NEC_BIT_SPACE_THR_US) &&
                       (u32Elapsed <= NEC_BIT_SPACE_MAX_US)) {
                u32Bit = 1UL;
            } else {
                s_u8DbgBits = (uint8_t)s_u32BitCnt;
                s_enState = IR_STATE_IDLE;
                break;
            }
            s_u32Shift |= (u32Bit << s_u32BitCnt);
            s_u32BitCnt++;
            s_u32LastCycles = u32Now;

            if (s_u32BitCnt >= NEC_BIT_NUM) {
                uint8_t u8Addr    = (uint8_t)(s_u32Shift & 0xFFU);
                uint8_t u8AddrInv = (uint8_t)((s_u32Shift >> 8U) & 0xFFU);
                uint8_t u8Cmd     = (uint8_t)((s_u32Shift >> 16U) & 0xFFU);
                uint8_t u8CmdInv  = (uint8_t)((s_u32Shift >> 24U) & 0xFFU);
                uint8_t u8Ok = (((uint8_t)(u8Addr ^ u8AddrInv) == 0xFFU) &&
                                ((uint8_t)(u8Cmd ^ u8CmdInv) == 0xFFU)) ? 1U : 0U;

                s_u8DbgBits  = (uint8_t)s_u32BitCnt;
                s_u8LastAddr = u8Addr;
                s_u8LastCmd  = u8Cmd;
                s_u8LastOk   = u8Ok;

                if (u8Ok != 0U) {
                    s_u8FrameAddr    = u8Addr;
                    s_u8FrameCmd     = u8Cmd;
                    s_u32FrameCycles = DWT->CYCCNT;
                    s_u8FrameReady   = 1U;
                }
                s_enState = IR_STATE_IDLE;
            }
        }
        break;
    }
}

/*******************************************************************************
 * 全局函数实现
 ******************************************************************************/
void IrNec_RxInit(void)
{
    stc_gpio_init_t stcGpioInit;
    stc_extint_init_t stcExtIntInit;
    stc_irq_signin_config_t stcIrqSignin;

    s_u32CyclesPerUs = SystemCoreClock / 1000000UL;
    if (s_u32CyclesPerUs == 0UL) {
        s_u32CyclesPerUs = 200UL;
    }
    s_enState      = IR_STATE_IDLE;
    s_u32BitCnt    = 0U;
    s_u32Shift     = 0UL;
    s_u8FrameReady = 0U;

    /* PB8 数字输入 + PCR.INTE：INTE 必须在这里置位，PB8 的信号才能
     * 到达 EIRQ8 边沿检测器。板上有 R14 10K 上拉到 3.3V。 */
    (void)GPIO_StructInit(&stcGpioInit);
    stcGpioInit.u16PinAttr = PIN_ATTR_DIGITAL;
    stcGpioInit.u16ExtInt  = PIN_EXTINT_ON;
    (void)GPIO_Init(GPIO_PORT_B, GPIO_PIN_08, &stcGpioInit);

    /* EXTINT8 双沿触发 */
    (void)EXTINT_StructInit(&stcExtIntInit);
    stcExtIntInit.u32Filter      = EXTINT_FILTER_OFF;
    stcExtIntInit.u32FilterClock = EXTINT_FCLK_DIV1;
    stcExtIntInit.u32Edge        = EXTINT_TRIG_BOTH;
    (void)EXTINT_Init(EXTINT_CH08, &stcExtIntInit);
    EXTINT_ClearExtIntStatus(EXTINT_CH08);

    /* INT_SRC_PORT_EIRQ8 -> INT008 */
    stcIrqSignin.enIntSrc    = INT_SRC_PORT_EIRQ8;
    stcIrqSignin.enIRQn      = INT008_IRQn;
    stcIrqSignin.pfnCallback = IrNec_RxCallback;
    /* 注册失败时不要打开 NVIC：IRQ008_Handler 会跳到空回调 -> HardFault。 */
    if (INTC_IrqSignIn(&stcIrqSignin) != LL_OK) {
        return;
    }
    NVIC_ClearPendingIRQ(INT008_IRQn);
    NVIC_SetPriority(INT008_IRQn, 1U);
    NVIC_EnableIRQ(INT008_IRQn);
}

uint8_t IrNec_GetFrame(ir_nec_frame_t *pstcFrame)
{
    uint32_t u32Primask;
    uint8_t u8Ready;

    if (pstcFrame == NULL) {
        return 0U;
    }

    u32Primask = __get_PRIMASK();
    __disable_irq();
    u8Ready = s_u8FrameReady;
    if (u8Ready != 0U) {
        pstcFrame->addr      = s_u8FrameAddr;
        pstcFrame->cmd       = s_u8FrameCmd;
        pstcFrame->valid     = 1U;
        pstcFrame->u32Cycles = s_u32FrameCycles;
        s_u8FrameReady       = 0U;
    }
    __set_PRIMASK(u32Primask);

    return u8Ready;
}

void IrNec_RxFlush(void)
{
    uint32_t u32Primask = __get_PRIMASK();

    __disable_irq();
    s_u8FrameReady = 0U;
    s_enState      = IR_STATE_IDLE;
    s_u32BitCnt    = 0U;
    s_u32Shift     = 0UL;
    s_u16DbgMarkUs  = 0U;
    s_u16DbgSpaceUs = 0U;
    s_u8DbgBits     = 0U;
    s_u8DbgFirst    = 0U;
    s_u8LastAddr    = 0U;
    s_u8LastCmd     = 0U;
    s_u8LastOk      = 0U;
    __set_PRIMASK(u32Primask);
}

uint32_t IrNec_GetEdgeCount(void)
{
    return s_u32EdgeCount;
}

void IrNec_GetDebug(uint16_t *pu16MarkUs, uint16_t *pu16SpaceUs, uint8_t *pu8Bits,
                    uint8_t *pu8LastAddr, uint8_t *pu8LastCmd, uint8_t *pu8LastOk)
{
    uint32_t u32Primask = __get_PRIMASK();

    __disable_irq();
    if (pu16MarkUs != NULL) {
        *pu16MarkUs = s_u16DbgMarkUs;
    }
    if (pu16SpaceUs != NULL) {
        *pu16SpaceUs = s_u16DbgSpaceUs;
    }
    if (pu8Bits != NULL) {
        *pu8Bits = s_u8DbgBits;
    }
    if (pu8LastAddr != NULL) {
        *pu8LastAddr = s_u8LastAddr;
    }
    if (pu8LastCmd != NULL) {
        *pu8LastCmd = s_u8LastCmd;
    }
    if (pu8LastOk != NULL) {
        *pu8LastOk = s_u8LastOk;
    }
    __set_PRIMASK(u32Primask);
}

/*******************************************************************************
 * 文件结束
 ******************************************************************************/
