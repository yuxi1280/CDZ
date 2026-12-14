/**
 *******************************************************************************
 * @file  charge_proto.h
 * @brief 充电控制串口协议（6 字节定长帧，~ 表示按位取反）。
 *
 * 帧格式：0x39 0x93 CMD DATA ~CMD ~DATA
 *
 *   关闭机器人充电     39 93 05 00 FA FF
 *   开启机器人充电     39 93 05 01 FA FE
 *   查询机器人充电状态 39 93 05 02 FA FD
 *   机器人充电回复     39 93 85 XX 7A ~XX   （XX：0 关，1 开）
 *   关闭充电桩充电     39 93 06 00 F9 FF
 *   开启充电桩充电     39 93 06 01 F9 FE
 *   查询充电桩充电状态 39 93 06 02 F9 FD
 *   充电桩充电回复     39 93 86 XX 79 ~XX   （XX：0 关，1 开）
 *******************************************************************************
 */
#ifndef __CHARGE_PROTO_H__
#define __CHARGE_PROTO_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>


#define CHARGE_PROTO_HDR0               (0x39U)
#define CHARGE_PROTO_HDR1               (0x93U)

#define CHARGE_PROTO_CMD_ROBOT          (0x05U)   /* 机器人充电命令       */
#define CHARGE_PROTO_CMD_EVSE           (0x06U)   /* 充电桩充电命令       */
#define CHARGE_PROTO_RPL_ROBOT          (0x85U)   /* 机器人充电回复       */
#define CHARGE_PROTO_RPL_EVSE           (0x86U)   /* 充电桩充电回复       */

#define CHARGE_PROTO_DATA_OFF           (0x00U)   /* 关闭                 */
#define CHARGE_PROTO_DATA_ON            (0x01U)   /* 开启                 */
#define CHARGE_PROTO_DATA_QUERY         (0x02U)   /* 查询状态             */


/* 硬件操作回调，由 main.c 实现 */
typedef struct {
    void (*pfnRobotSwitch)(uint8_t u8On);   /* 机器人充电开关：0 关，1 开 */
    /* 充电桩充电开关：0 关，1 开。
     * 返回 1 = 1s 内收到从机红外回帧；返回 0 = 超时没收到。 */
    uint8_t (*pfnEvseSwitch)(uint8_t u8On);
    void (*pfnTx)(const uint8_t *pu8Data, uint16_t u16Len);
} charge_proto_ops_t;


/**
 * @brief  初始化协议解析器并绑定硬件操作回调。
 * @param  pstcOps: 回调表（生命周期由调用方保证）
 * @retval 无
 */
void ChargeProto_Init(const charge_proto_ops_t *pstcOps);

/**
 * @brief  逐字节喂入串口数据；解析到合法帧后执行动作并回复状态。
 * @param  u8Byte: 收到的字节
 * @retval 无
 * @note   执行动作可能阻塞（继电器脉冲约 200ms、红外帧约 68ms），
 *         期间串口接收由中断缓冲。
 */
void ChargeProto_Feed(uint8_t u8Byte);

#ifdef __cplusplus
}
#endif

#endif /* __CHARGE_PROTO_H__ */
