/**
 *******************************************************************************
 * @file  bsp_relay.c
 * @brief 锁存继电器驱动，通过 CN8023A H 桥驱动器控制。
 @verbatim
   Change Logs:
   Date             Author          Notes
   2026-07-31       CDT             First version
   2026-08-03       CDT             Rewrite: drive via CN8023A H-bridges
                                    (verified from board netlist CDZ-HC460-V2).
 @endverbatim
 *******************************************************************************
 *
 * 硬件说明（来自网表 CDZ-HC460-V2.net）：
 *   两片 CN8023A 双向继电器驱动器，各驱动一只 HFE10-2/24 双线圈锁存
 *   继电器（U8 / U9）。两只继电器同步动作（充电负载的 L/N 相，
 *   并联用于 50A 以上电流）。
 *
 *     U5 (CN8023A) 驱动继电器 U8：
 *        INA = PA3,  INB = PA4   (OUTA/OUTB -> U8 线圈两端)
 *     U6 (CN8023A) 驱动继电器 U9：
 *        INA = PB6,  INB = PB5   (OUTA/OUTB -> U9 线圈两端)
 *
 * CN8023A 真值表（VDD = 24V）：
 *     INA INB -> OUTA OUTB
 *      0   0      Hi-Z  Hi-Z   (关断，约 42k 下拉到 GND)
 *      1   0        1     0    (电流一个方向 -> SET 置位)
 *      0   1        0     1    (电流另一方向 -> RESET 复位)
 *      1   1        0     0    (关断)
 *   INA/INB 内部下拉，故 MCU 输出 0 / 高阻 => 关断。
 *
 * 动作时序（两只继电器同步）：
 *     OPEN  (SET 置位)  : PA3=1, PB6=1, PA4=0, PB5=0  (U5 与 U6 均 INA=1, INB=0)
 *     CLOSE (RESET 复位): PA4=1, PB5=1, PA3=0, PB6=0  (U5 与 U6 均 INA=0, INB=1)
 *     OFF               : 四路全 0
 *
 * 注意：若实际继电器模组上 OPEN/CLOSE 方向反了，
 *       交换下方 INA/INB 定义即可（互换 SET/RESET 极性）。
 *******************************************************************************
 */
/*******************************************************************************
 * 包含文件
 ******************************************************************************/
#include "bsp_relay.h"

/*******************************************************************************
 * 本地类型定义 ('typedef')
 ******************************************************************************/
typedef enum {
    RELAY_IDLE = 0,
    RELAY_OPENING,
    RELAY_CLOSING,
} relay_state_t;

/*******************************************************************************
 * 本地预处理符号/宏 ('#define')
 ******************************************************************************/
/* ---- U5 (CN8023A) -> 继电器 U8 ---- */
#define U5_INA_PORT         (GPIO_PORT_A)
#define U5_INA_PIN          (GPIO_PIN_03)   /* PA3 : U5 INA  -> U8 SET  方向 */
#define U5_INB_PORT         (GPIO_PORT_A)
#define U5_INB_PIN          (GPIO_PIN_04)   /* PA4 : U5 INB  -> U8 RESET 方向 */

/* ---- U6 (CN8023A) -> 继电器 U9 ---- */
#define U6_INA_PORT         (GPIO_PORT_B)
#define U6_INA_PIN          (GPIO_PIN_06)   /* PB6 : U6 INA -> U9 SET  方向 */
#define U6_INB_PORT         (GPIO_PORT_B)
#define U6_INB_PIN          (GPIO_PIN_05)   /* PB5 : U6 INB -> U9 RESET 方向 */

/*******************************************************************************
 * 本地变量定义 ('static')
 ******************************************************************************/
static relay_state_t s_enState = RELAY_IDLE;
static uint32_t s_u32StartCycles = 0U;
static uint32_t s_u32CyclesPerUs = 200U;

/*******************************************************************************
 * 本地函数原型 ('static')
 ******************************************************************************/
static void Relay_AllOff(void);

/*******************************************************************************
 * 函数实现 - 全局 ('extern') 与本地 ('static')
 ******************************************************************************/
/**
 * @brief  关断全部四路 CN8023A 输入（两只继电器均失电）。
 *         INA=INB=0 => OUTA/OUTB 高阻。
 * @param  无
 * @retval 无
 */
static void Relay_AllOff(void)
{
    GPIO_ResetPins(U5_INA_PORT, U5_INA_PIN);   /* PA3 = 0 */
    GPIO_ResetPins(U5_INB_PORT, U5_INB_PIN);   /* PA4 = 0 */
    GPIO_ResetPins(U6_INA_PORT, U6_INA_PIN);   /* PB6 = 0 */
    GPIO_ResetPins(U6_INB_PORT, U6_INB_PIN);   /* PB5 = 0 */
}

/**
 * @brief  初始化继电器驱动（所有线圈断电）。
 * @param  无
 * @retval 无
 */
void Relay_Init(void)
{
    s_u32CyclesPerUs = SystemCoreClock / 1000000U;
    if (s_u32CyclesPerUs == 0U) {
        s_u32CyclesPerUs = 200U;   /* 200MHz 时的兜底值 */
    }
    Relay_AllOff();
    s_enState = RELAY_IDLE;
}

/**
 * @brief  驱动两只继电器向 SET（OPEN）方向通电，持续 RELAY_PULSE_MS。
 *         PA3=1, PB6=1, PA4=0, PB5=0  (U5 与 U6 均 INA=1, INB=0)。
 * @param  无
 * @retval 无
 */
void Relay_Open(void)
{
    /* 脉冲进行中忽略重复触发；否则起始时间戳会一直被重置，脉冲永远不释放。*/
    if (s_enState != RELAY_IDLE) {
        return;
    }
    /* 先拉低 RESET 线（天然互锁）*/
    GPIO_ResetPins(U5_INB_PORT, U5_INB_PIN);   /* PA4 = 0 */
    GPIO_ResetPins(U6_INB_PORT, U6_INB_PIN);   /* PB5 = 0 */
    /* 再拉高 SET 线 */
    GPIO_SetPins  (U5_INA_PORT, U5_INA_PIN);   /* PA3 = 1 */
    GPIO_SetPins  (U6_INA_PORT, U6_INA_PIN);   /* PB6 = 1 */

    s_enState        = RELAY_OPENING;
    s_u32StartCycles = DWT->CYCCNT;
}


/**
 * @brief  驱动两只继电器向 RESET（CLOSE）方向通电，持续 RELAY_PULSE_MS。
 *         PA4=1, PB5=1, PA3=0, PB6=0  (U5 与 U6 均 INA=0, INB=1)。
 * @param  无
 * @retval 无
 */
void Relay_Close(void)
{
    /* 脉冲进行中忽略重复触发。*/
    if (s_enState != RELAY_IDLE) {
        return;
    }
    /* 先拉低 SET 线（天然互锁）*/
    GPIO_ResetPins(U5_INA_PORT, U5_INA_PIN);   /* PA3 = 0 */
    GPIO_ResetPins(U6_INA_PORT, U6_INA_PIN);   /* PB6 = 0 */
    /* 再拉高 RESET 线 */
    GPIO_SetPins  (U5_INB_PORT, U5_INB_PIN);   /* PA4 = 1 */
    GPIO_SetPins  (U6_INB_PORT, U6_INB_PIN);   /* PB5 = 1 */

    s_enState        = RELAY_CLOSING;
    s_u32StartCycles = DWT->CYCCNT;
}

/**
 * @brief  脉冲时间到达后给线圈断电。非阻塞。
 * @param  无
 * @retval 无
 */
void Relay_Tick(void)
{
    uint32_t elapsedUs;

    if (s_enState == RELAY_IDLE) {
        return;
    }

    elapsedUs = (DWT->CYCCNT - s_u32StartCycles) / s_u32CyclesPerUs;
    if (elapsedUs >= ((uint32_t)RELAY_PULSE_MS * 1000U)) {
        Relay_AllOff();
        s_enState = RELAY_IDLE;
    }
}

/*******************************************************************************
 * 文件结束（未截断）
 ******************************************************************************/
