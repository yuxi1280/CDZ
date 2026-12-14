/**
 *******************************************************************************
 * @file  bsp_ir.c
 * @brief NEC 红外接收驱动（DYWH-IRM-3638J16，接在 PB8）。
 @verbatim
   Change Logs:
   Date             Author          Notes
   2026-07-31       CDT             First version
 @endverbatim
 *******************************************************************************
 */
/*******************************************************************************
 * 包含文件
 ******************************************************************************/
#include "bsp_ir.h"
#include <stdbool.h>

/*******************************************************************************
 * 本地类型定义 ('typedef')
 ******************************************************************************/
/* 红外接收头输出为低有效：空闲/间隔 = 高电平，mark（载波突发）= 低电平。
 * NEC 帧以下降沿开始（9ms leader mark 的起始）。*/
typedef enum {
    IR_STATE_IDLE = 0,      /* 等待起始下降沿                     */
    IR_STATE_LEADER_MARK,   /* 测量 9ms leader mark（引脚为低）   */
    IR_STATE_LEADER_SPACE,  /* 测量 4.5ms leader space（引脚为高）*/
    IR_STATE_BIT,           /* 解码 32 位数据                     */
} ir_state_t;

/*******************************************************************************
 * 本地预处理符号/宏 ('#define')
 ******************************************************************************/
/* NEC 时序阈值，单位微秒（带容差）。
 *   leader mark   ~ 9000us
 *   leader space  ~ 4500us（新帧）/ ~ 2250us（重复码）
 *   bit mark      ~ 560us
 *   bit space '0' ~ 560us,  '1' ~ 1690us                                  */
#define NEC_LEADER_MARK_MIN          (7000U)
#define NEC_LEADER_MARK_MAX         (11000U)
#define NEC_LEADER_SPACE_MIN         (3500U)
#define NEC_LEADER_SPACE_MAX         (5500U)
#define NEC_REPEAT_SPACE_MIN         (1800U)
#define NEC_REPEAT_SPACE_MAX         (2800U)

#define NEC_BIT_MARK_MIN              (250U)   /* 有效 bit mark 时长        */
#define NEC_BIT_MARK_MAX             (1200U)
#define NEC_BIT_SPACE_MIN             (200U)   /* 有效 bit space 时长       */
#define NEC_BIT_SPACE_THR            (1100U)   /* < THR => '0', >= THR => '1' */
#define NEC_BIT_SPACE_MAX            (2300U)

#define NEC_FRAME_TIMEOUT_US        (15000U)   /* 卡死帧放弃阈值            */

#define NEC_BIT_NUM                     (32U)

/* NEC 发送时序（微秒），与 app/JQR_UART 发射端 App_IrSendNec 一致 */
#define NEC_TX_LEADER_MARK_US        (9000U)
#define NEC_TX_LEADER_SPACE_US       (4500U)
#define NEC_TX_BIT_MARK_US            (560U)
#define NEC_TX_BIT_SPACE_0_US         (560U)
#define NEC_TX_BIT_SPACE_1_US        (1690U)
#define NEC_TX_STOP_MARK_US           (560U)
#define NEC_TX_CARRIER_CHUNK_US        (26U)   /* 38.5kHz 一个完整载波周期 */
#define NEC_TX_CARRIER_HALF_US         (13U)   /* 半个载波周期             */
#define NEC_TX_REPLY_TAIL_BYTE       (0xFFU)   /* 回复帧末尾追加的字节      */

/*******************************************************************************
 * 本地变量定义 ('static')
 ******************************************************************************/
static uint32_t s_u32CyclesPerUs = 200U;   /* 每微秒 CPU 时钟周期数         */

static volatile ir_state_t s_enState = IR_STATE_IDLE;
static volatile uint32_t   s_u32LastCycles = 0U;
static volatile uint32_t   s_u32BitCnt = 0U;
static volatile uint32_t   s_u32Shift = 0U;

static volatile bool       s_bFrameReady = false;
static volatile uint16_t   s_u16Addr = 0U;
static volatile uint16_t   s_u16Cmd  = 0U;

/* ---- 诊断计数 / tick（遥控活动指示）----
 * s_bEdgeTick   : 每次突发起始边沿（IDLE 时 NEC leader 的下降沿）置位。
 *                 主循环读取并清零它来蜂鸣 -> 证明红外信号到达 PB8
 *                 且 EXINT8 中断触发。
 * s_u32EdgeCnt  : ISR 进入总次数（粗略调试计数）。
 * s_u32FrameOk  : 成功解码的帧总数。*/
static volatile bool       s_bEdgeTick = false;
static volatile uint32_t   s_u32EdgeCnt = 0U;
static volatile uint32_t   s_u32FrameOk = 0U;

/*******************************************************************************
 * 本地函数原型 ('static')
 ******************************************************************************/
static void IR_DwtInit(void);
static void IR_Eirq8Callback(void);
static void IR_TxDelayUs(uint32_t u32Us);
static void IR_TxCarrier(uint32_t u32Us);
static void IR_TxBit(uint8_t u8Bit);

/*******************************************************************************
 * 函数实现 - 全局 ('extern') 与本地 ('static')
 ******************************************************************************/
/**
 * @brief  使能 Cortex-M4 DWT 周期计数器（作为时序基准）。
 * @param  无
 * @retval 无
 */
static void IR_DwtInit(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;  /* 使能 trace           */
    DWT->CYCCNT = 0UL;                                /* 清零计数器           */
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;            /* 开始计数             */
}

/**
 * @brief  EXINT08 中断回调（PB8 双沿）。
 *         实现 NEC 解码状态机。
 * @param  无
 * @retval 无
 */
static void IR_Eirq8Callback(void)
{
    uint32_t now = DWT->CYCCNT;
    uint32_t elapsed;
    en_pin_state_t pin;

    /* 先清外部中断标志 */
    EXTINT_ClearExtIntStatus(IR_EXINT_CH);

    /* 诊断：统计每次 ISR 进入 */
    s_u32EdgeCnt++;

    /* 当前引脚电平：高 => space/空闲，低 => mark */
    pin = GPIO_ReadInputPins(IR_RX_PORT, IR_RX_PIN);

    if (s_enState == IR_STATE_IDLE) {
        /* 下降沿开启 leader mark */
        if (pin == PIN_RESET) {
            /* 诊断：通知主循环红外突发已开始 */
            s_bEdgeTick = true;
            s_u32LastCycles = now;
            s_u32BitCnt     = 0U;
            s_u32Shift      = 0U;
            s_enState       = IR_STATE_LEADER_MARK;
        }
        return;
    }

    elapsed = (now - s_u32LastCycles) / s_u32CyclesPerUs;

    /* 防止帧卡死 */
    if (elapsed > NEC_FRAME_TIMEOUT_US) {
        s_enState = IR_STATE_IDLE;
        return;
    }

    switch (s_enState) {
    case IR_STATE_LEADER_MARK:
        /* 上升沿结束 9ms leader mark */
        if ((pin == PIN_SET) &&
            (elapsed >= NEC_LEADER_MARK_MIN) && (elapsed <= NEC_LEADER_MARK_MAX)) {
            s_u32LastCycles = now;
            s_enState       = IR_STATE_LEADER_SPACE;
        } else {
            s_enState = IR_STATE_IDLE;
        }
        break;

    case IR_STATE_LEADER_SPACE:
        /* 下降沿结束 leader space（新帧或重复码）*/
        if (pin == PIN_RESET) {
            if ((elapsed >= NEC_LEADER_SPACE_MIN) && (elapsed <= NEC_LEADER_SPACE_MAX)) {
                /* 新帧：开始解码数据位 */
                s_u32LastCycles = now;
                s_u32BitCnt     = 0U;
                s_u32Shift      = 0U;
                s_enState       = IR_STATE_BIT;
            } else if ((elapsed >= NEC_REPEAT_SPACE_MIN) &&
                       (elapsed <= NEC_REPEAT_SPACE_MAX)) {
                /* 重复码：继电器切换场景下忽略 */
                s_enState = IR_STATE_IDLE;
            } else {
                s_enState = IR_STATE_IDLE;
            }
        } else {
            s_enState = IR_STATE_IDLE;
        }
        break;

    case IR_STATE_BIT:
    default:
        if (pin == PIN_SET) {
            /* 上升沿：刚结束一个 bit mark（~560us）。宽松校验。*/
            if ((elapsed >= NEC_BIT_MARK_MIN) && (elapsed <= NEC_BIT_MARK_MAX)) {
                s_u32LastCycles = now;
            } else {
                s_enState = IR_STATE_IDLE;
            }
        } else {
            /* 下降沿：刚结束一个 bit space -> 判定该位的值 */
            uint32_t bit;
            if ((elapsed >= NEC_BIT_SPACE_MIN) && (elapsed < NEC_BIT_SPACE_THR)) {
                bit = 0U;
            } else if ((elapsed >= NEC_BIT_SPACE_THR) && (elapsed <= NEC_BIT_SPACE_MAX)) {
                bit = 1U;
            } else {
                s_enState = IR_STATE_IDLE;
                break;
            }
            s_u32Shift |= (bit << s_u32BitCnt);
            s_u32BitCnt++;
            s_u32LastCycles = now;

            if (s_u32BitCnt >= NEC_BIT_NUM) {
                /* 帧完成：解析 addr / ~addr / cmd / ~cmd（LSB first）*/
                uint8_t addr   = (uint8_t)(s_u32Shift        & 0xFFU);
                uint8_t addr_i = (uint8_t)((s_u32Shift >> 8)  & 0xFFU);
                uint8_t cmd    = (uint8_t)((s_u32Shift >> 16) & 0xFFU);
                uint8_t cmd_i  = (uint8_t)((s_u32Shift >> 24) & 0xFFU);

                if (((uint8_t)(addr ^ addr_i) == 0xFFU) &&
                    ((uint8_t)(cmd  ^ cmd_i)  == 0xFFU)) {
                    s_u16Addr = (uint16_t)(((uint16_t)addr << 8) | addr_i);
                    s_u16Cmd  = (uint16_t)(((uint16_t)cmd  << 8) | cmd_i);
                    s_bFrameReady = true;
                    s_u32FrameOk++;   /* 诊断 */
                }
                s_enState = IR_STATE_IDLE;
            }
        }
        break;
    }
}

/**
 * @brief  初始化红外接收。
 *         - 使能 DWT 周期计数器（时序基准）。
 *         - 配置 EXINT08 在 PB8 上做双沿检测。
 *         - 注册 EIRQ8 中断（INT008）。
 * @note   必须在系统时钟配置好之后调用，使 SystemCoreClock 反映真实 CPU 频率。
 * @param  无
 * @retval 无
 */
void IR_Init(void)
{
    stc_extint_init_t stcExtIntInit;
    stc_irq_signin_config_t stcIrqSignin;

    /* 每微秒 CPU 时钟周期数（SystemCoreClock 必须已更新）*/
    s_u32CyclesPerUs = SystemCoreClock / 1000000U;
    if (s_u32CyclesPerUs == 0U) {
        s_u32CyclesPerUs = 200U;   /* 200MHz 兜底值 */
    }
    IR_DwtInit();

    /* PB8 已在 App_PortCfg() 配为数字输入 */
    (void)EXTINT_StructInit(&stcExtIntInit);
    stcExtIntInit.u32Filter      = EXTINT_FILTER_OFF;
    stcExtIntInit.u32FilterClock = EXTINT_FCLK_DIV1;
    stcExtIntInit.u32Edge        = EXTINT_TRIG_BOTH;
    (void)EXTINT_Init(IR_EXINT_CH, &stcExtIntInit);
    EXTINT_ClearExtIntStatus(IR_EXINT_CH);

    /* 映射 EIRQ8 -> INT008 并注册回调 */
    stcIrqSignin.enIntSrc    = INT_SRC_PORT_EIRQ8;
    stcIrqSignin.enIRQn      = INT008_IRQn;
    stcIrqSignin.pfnCallback = IR_Eirq8Callback;
    (void)INTC_IrqSignIn(&stcIrqSignin);

    NVIC_ClearPendingIRQ(INT008_IRQn);
    NVIC_SetPriority(INT008_IRQn, DDL_IRQ_PRIO_05);
    NVIC_EnableIRQ(INT008_IRQn);
}

/**
 * @brief  非阻塞获取新解码的 NEC 帧。
 * @param  [out] u16Addr: 16 位地址字段（addr | ~addr）
 * @param  [out] u16Cmd: 16 位命令字段（cmd | ~cmd）
 * @retval true:  有新帧（输出参数已填充）
 * @retval false: 无新帧
 * @note   重复码被静默忽略（适合继电器切换）。仅上报完整解码且有效的帧。
 */
bool IR_GetFrame(uint16_t *u16Addr, uint16_t *u16Cmd)
{
    uint32_t primask = __get_PRIMASK();
    bool ready;

    __disable_irq();
    ready = s_bFrameReady;
    if (ready) {
        *u16Addr = s_u16Addr;
        *u16Cmd  = s_u16Cmd;
        s_bFrameReady = false;
    }
    __set_PRIMASK(primask);
    return ready;
}

/**
 * @brief  原子地测试并清零"已见边沿"tick。
 *         EXINT8 ISR 在每次突发起始边沿（NEC leader mark 的下降沿）置位。
 *         读取时原子清零。作为遥控活动指示：若按遥控时此函数从不返回 true，
 *         说明红外信号未到达 PB8 或 EXINT8 中断未触发。
 * @retval true:  自上次调用以来至少见到一个新边沿
 * @retval false: 无新边沿
 */
bool IR_GetEdgeTick(void)
{
    uint32_t primask = __get_PRIMASK();
    bool tick;

    __disable_irq();
    tick = s_bEdgeTick;
    s_bEdgeTick = false;
    __set_PRIMASK(primask);
    return tick;
}

/**
 * @brief  自启动以来 EXINT8 ISR 进入总次数（调试用）。
 *         非原子读，但作为粗略诊断计数足够。
 * @retval 边沿计数
 */
uint32_t IR_GetEdgeCount(void)
{
    return s_u32EdgeCnt;
}

/**
 * @brief  自启动以来成功解码的 NEC 帧总数。
 * @retval 帧计数
 */
uint32_t IR_GetFrameOkCount(void)
{
    return s_u32FrameOk;
}

/**
 * @brief  DWT 忙等指定微秒数（用于 NEC 的 space 段与载波半周期）。
 * @param  u32Us: 延时长度（微秒）
 * @retval 无
 */
static void IR_TxDelayUs(uint32_t u32Us)
{
    uint32_t u32Start  = DWT->CYCCNT;
    uint32_t u32Cycles = u32Us * s_u32CyclesPerUs;

    while ((DWT->CYCCNT - u32Start) < u32Cycles) {
        ;
    }
}

/**
 * @brief  在 IR_TX_PIN 上输出一段 38kHz 载波（NEC 的 mark 段）。
 *         每个 26us 周期：高 13us + 低 13us；结束时强制拉低。
 * @param  u32Us: 载波持续时间（微秒）
 * @retval 无
 */
static void IR_TxCarrier(uint32_t u32Us)
{
    while (u32Us >= NEC_TX_CARRIER_CHUNK_US) {
        GPIO_SetPins(IR_TX_PORT, IR_TX_PIN);
        IR_TxDelayUs(NEC_TX_CARRIER_HALF_US);
        GPIO_ResetPins(IR_TX_PORT, IR_TX_PIN);
        IR_TxDelayUs(NEC_TX_CARRIER_HALF_US);
        u32Us -= NEC_TX_CARRIER_CHUNK_US;
    }
    GPIO_ResetPins(IR_TX_PORT, IR_TX_PIN);
}

/**
 * @brief  发送一个数据位：560us mark + 560/1690us space。
 * @param  u8Bit: 0 -> 短 space，非 0 -> 长 space
 * @retval 无
 */
static void IR_TxBit(uint8_t u8Bit)
{
    IR_TxCarrier(NEC_TX_BIT_MARK_US);
    IR_TxDelayUs((u8Bit != 0U) ? NEC_TX_BIT_SPACE_1_US : NEC_TX_BIT_SPACE_0_US);
}

/**
 * @brief  发送一个 NEC 帧（回复用）：9ms mark + 4.5ms space +
 *         addr/~addr/cmd/~cmd 四字节（LSB first）+ 末尾追加 0xFF + 停止位。
 * @param  u16Addr: 地址字段（低字节 = addr，高字节 = ~addr）
 * @param  u16Cmd:  命令字段（低字节 = cmd，高字节 = ~cmd）
 * @retval 无
 */
void IR_SendFrame(uint16_t u16Addr, uint16_t u16Cmd)
{
    uint8_t  au8Data[5];
    uint32_t primask = __get_PRIMASK();

    au8Data[0] = (uint8_t)(u16Addr & 0xFFU);
    au8Data[1] = (uint8_t)((u16Addr >> 8U) & 0xFFU);
    au8Data[2] = (uint8_t)(u16Cmd & 0xFFU);
    au8Data[3] = (uint8_t)((u16Cmd >> 8U) & 0xFFU);
    au8Data[4] = NEC_TX_REPLY_TAIL_BYTE;

    /* 发射期间屏蔽中断：接收头可能拾取自身发射，若解码会形成
     * "收到 -> 回复 -> 再收到"的无限回环。*/
    __disable_irq();

    IR_TxCarrier(NEC_TX_LEADER_MARK_US);
    IR_TxDelayUs(NEC_TX_LEADER_SPACE_US);
    for (uint8_t u8Byte = 0U; u8Byte < (uint8_t)(sizeof(au8Data)); u8Byte++) {
        for (uint8_t u8Bit = 0U; u8Bit < 8U; u8Bit++) {
            IR_TxBit((uint8_t)((au8Data[u8Byte] >> u8Bit) & 0x01U));
        }
    }
    IR_TxCarrier(NEC_TX_STOP_MARK_US);

    /* 丢弃发射期间可能残留的半帧状态与边沿 */
    s_enState = IR_STATE_IDLE;
    EXTINT_ClearExtIntStatus(IR_EXINT_CH);
    NVIC_ClearPendingIRQ(INT008_IRQn);

    __set_PRIMASK(primask);
}

/*******************************************************************************
 * 文件结束（未截断）
 ******************************************************************************/
