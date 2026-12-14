/**
 *******************************************************************************
 * @file  ir_nec.h
 * @brief NEC 红外接收（PB8，EXINT8 双沿中断 + DWT 测宽）。
 *
 * 接收头 DYWH-IRM-3638J16 接 PB8，输出低电平有效：
 *   空闲/间隔 = 高电平，载波突发（mark）= 低电平。
 * 方案与从机 app\cdz_ir_tran\source\bsp_ir.c 一致（同芯片、同接收头、
 * 同引脚，已验证），本机只接收不回发。
 *******************************************************************************
 */
#ifndef __IR_NEC_H__
#define __IR_NEC_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/*******************************************************************************
 * 类型定义
 ******************************************************************************/
typedef struct {
    uint8_t addr;       /* 地址字节（低字节）           */
    uint8_t cmd;        /* 命令字节                     */
    uint8_t valid;      /* 1 = 有效帧                   */
    uint32_t u32Cycles; /* 整帧解完时刻的 DWT 计数值    */
} ir_nec_frame_t;

/*******************************************************************************
 * 函数原型
 ******************************************************************************/
/**
 * @brief  初始化 PB8 红外接收（TMRA_4 通道 3 输入捕获 + INT084）。
 * @note   必须在时钟和 DWT 配置好之后、LL_PERIPH_WP 之前调用。
 * @param  无
 * @retval 无
 */
void IrNec_RxInit(void);

/**
 * @brief  非阻塞获取一帧解码完成的 NEC 数据。
 * @param  [out] pstcFrame: 输出的地址/命令
 * @retval 1: 取到有效帧
 * @retval 0: 无新帧
 */
uint8_t IrNec_GetFrame(ir_nec_frame_t *pstcFrame);

/**
 * @brief  丢弃已缓存/半解的帧，回到等待引导码状态。
 * @note   发射红外前调用，避免把本机发射的帧（接收头自拾取）当成回帧。
 * @param  无
 * @retval 无
 */
void IrNec_RxFlush(void);

/**
 * @brief  自启动以来 EXINT8 中断进入总次数（诊断用）。
 * @retval 边沿计数
 */
uint32_t IrNec_GetEdgeCount(void);

/**
 * @brief  最近一次解码尝试的诊断信息（定位解码失败原因用）。
 * @param  [out] pu16MarkUs:  引导码 mark 实测宽度（us，Flush 后第一次失败时记录）
 * @param  [out] pu16SpaceUs: 引导码 space 实测宽度（us，同上）
 * @param  [out] pu8Bits:     最近一次尝试解到的位数（0~32）
 * @param  [out] pu8LastAddr: 最近一个解满 32 位的原始地址字节
 * @param  [out] pu8LastCmd:  最近一个解满 32 位的原始命令字节
 * @param  [out] pu8LastOk:   该帧反码校验是否通过（1 = 通过）
 * @retval 无
 */
void IrNec_GetDebug(uint16_t *pu16MarkUs, uint16_t *pu16SpaceUs, uint8_t *pu8Bits,
                    uint8_t *pu8LastAddr, uint8_t *pu8LastCmd, uint8_t *pu8LastOk);

#ifdef __cplusplus
}
#endif

#endif /* __IR_NEC_H__ */
