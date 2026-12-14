/**
 *******************************************************************************
 * @file  bsp_ir.h
 * @brief NEC 红外接收驱动（DYWH-IRM-3638J16，接在 PB8）。
 *        解码使用 EXINT08 双沿中断加 Cortex-M4 DWT 周期计数器，
 *        实现精确的脉宽测量。
 @verbatim
   Change Logs:
   Date             Author          Notes
   2026-07-31       CDT             First version
 @endverbatim
 *******************************************************************************
 */
#ifndef __BSP_IR_H__
#define __BSP_IR_H__

/* C++ 编译时做 C 链接 */
#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include "main.h"

/*******************************************************************************
 * 全局预处理符号/宏 ('#define')
 ******************************************************************************/
/*
 * 遥控器定义（NEC 协议）。
 *   地址字节    = 0x00   (~addr = 0xFF)   -> 16 位地址字段 0x00FF
 *   按键1 cmd   = 0x45   (~cmd  = 0xBA)   -> 16 位命令字段 0x45BA
 *   按键2 cmd   = 0x46   (~cmd  = 0xB9)   -> 16 位命令字段 0x46B9
 *
 * 经 UART1 调试输出实测核实（2026-08-03）：遥控器发送
 * [0x00, 0xFF, cmd, ~cmd]，即 addr=0x00（并非最初以为的 0xFF）。
 * 解码器以 (addr<<8)|~addr = 0x00FF 上报地址。
 * 命令字节（0x45 / 0x46）与原始规格一致。
 */
#define IR_NEC_ADDR             (0x00FFU)
#define IR_NEC_CMD_OPEN         (0x45BAU)   /* 按键1 -> +open  */
#define IR_NEC_CMD_CLOSE        (0x46B9U)   /* 按键2 -> +close */

/* 红外接收头输入引脚：PB8 路由到 EXINT 通道 8 */
#define IR_RX_PORT              (GPIO_PORT_B)
#define IR_RX_PIN               (GPIO_PIN_08)
#define IR_EXINT_CH             (EXTINT_CH08)

/* 红外发射引脚（回复帧）：PB9 = IR_OUT（与 app/JQR_UART 发射端一致）。
 * 该脚原复用为 TIMA-4-PWM4，这里改为普通 GPIO 输出，38kHz 载波由
 * bsp_ir.c 软件翻转产生。*/
#define IR_TX_PORT              (GPIO_PORT_B)
#define IR_TX_PIN               (GPIO_PIN_09)

/*******************************************************************************
 * 全局函数原型（定义在 C 源文件中）
 ******************************************************************************/
/**
 * @brief  初始化红外接收。
 *         - 使能 DWT 周期计数器（时序基准）。
 *         - 配置 EXINT08 在 PB8 上做双沿检测。
 *         - 注册 EIRQ8 中断（INT008）。
 * @note   必须在系统时钟配置好之后调用，使 SystemCoreClock 反映真实 CPU 频率。
 * @param  无
 * @retval 无
 */
void IR_Init(void);

/**
 * @brief  非阻塞获取新解码的 NEC 帧。
 * @param  [out] u16Addr: 16 位地址字段（addr | ~addr）
 * @param  [out] u16Cmd: 16 位命令字段（cmd | ~cmd）
 * @retval true:  有新帧（输出参数已填充）
 * @retval false: 无新帧
 * @note   重复码被静默忽略（适合继电器切换）。仅上报完整解码且有效的帧。
 */
bool IR_GetFrame(uint16_t *u16Addr, uint16_t *u16Cmd);

/**
 * @brief  原子地测试并清零"已见边沿"tick。
 *         EXINT8 ISR 在每次突发起始边沿（NEC leader mark 的下降沿）置位。
 *         读取时原子清零。作为遥控活动指示：若按遥控时此函数从不返回 true，
 *         说明红外信号未到达 PB8 或 EXINT8 中断未触发。
 * @retval true:  自上次调用以来至少见到一个新边沿
 * @retval false: 无新边沿
 */
bool IR_GetEdgeTick(void);

/**
 * @brief  自启动以来 EXINT8 ISR 进入总次数（调试用）。
 *         非原子读，但作为粗略诊断计数足够。
 * @retval 边沿计数
 */
uint32_t IR_GetEdgeCount(void);

/**
 * @brief  自启动以来成功解码的 NEC 帧总数。
 * @retval 帧计数
 */
uint32_t IR_GetFrameOkCount(void);

/**
 * @brief  在 PB9 上发送一个 NEC 帧（38kHz 软件载波，阻塞约 77ms）。
 *         帧内容：addr/~addr/cmd/~cmd 四字节 + 末尾追加 0xFF。
 *         字段按传入值原样发送，调用方无需关心反码。
 * @param  u16Addr: 地址字段（低字节 = addr，高字节 = ~addr）
 * @param  u16Cmd:  命令字段（低字节 = cmd，高字节 = ~cmd）
 * @note   DWT 周期计数器必须已由 IR_Init() 使能。
 * @note   发射期间屏蔽中断，避免接收头拾取自身发射后再次解码，
 *         形成"收到 -> 回复 -> 再收到"的死循环。
 */
void IR_SendFrame(uint16_t u16Addr, uint16_t u16Cmd);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_IR_H__ */

/*******************************************************************************
 * 文件结束（未截断）
 ******************************************************************************/
