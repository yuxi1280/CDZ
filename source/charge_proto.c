/**
 *******************************************************************************
 * @file  charge_proto.c
 * @brief 充电控制串口协议解析与回复。
 *
 * 帧格式：0x39 0x93 CMD DATA ~CMD ~DATA
 *   CMD  = 0x05 机器人充电 / 0x06 充电桩充电
 *   DATA = 0x00 关闭 / 0x01 开启 / 0x02 查询
 *   回复 = 0x85（机器人）/ 0x86（充电桩），DATA 为当前状态（0 关，1 开）
 *******************************************************************************
 */

#include "charge_proto.h"
#include <stddef.h>


typedef enum {
    FRAME_STATE_HDR0 = 0,       /* 等待 0x39                            */
    FRAME_STATE_HDR1,           /* 等待 0x93                            */
    FRAME_STATE_CMD,            /* 接收命令字节                         */
    FRAME_STATE_DATA,           /* 接收数据字节                         */
    FRAME_STATE_CMD_INV,        /* 接收 ~命令                           */
    FRAME_STATE_DATA_INV,       /* 接收 ~数据，校验后处理               */
} frame_state_t;


static const charge_proto_ops_t *s_pstcOps;
static frame_state_t s_enState = FRAME_STATE_HDR0;
static uint8_t s_u8Cmd;
static uint8_t s_u8Data;
static uint8_t s_u8CmdInv;
static uint8_t s_u8RobotState;      /* 机器人充电状态：0 关，1 开 */
static uint8_t s_u8EvseState;       /* 充电桩充电状态：0 关，1 开 */


static void ChargeProto_SendFrame(uint8_t u8Cmd, uint8_t u8Data)
{
    uint8_t au8Frame[6];

    au8Frame[0] = CHARGE_PROTO_HDR0;
    au8Frame[1] = CHARGE_PROTO_HDR1;
    au8Frame[2] = u8Cmd;
    au8Frame[3] = u8Data;
    au8Frame[4] = (uint8_t)(~u8Cmd);
    au8Frame[5] = (uint8_t)(~u8Data);

    if ((s_pstcOps != NULL) && (s_pstcOps->pfnTx != NULL)) {
        s_pstcOps->pfnTx(au8Frame, (uint16_t)sizeof(au8Frame));
    }
}

static void ChargeProto_HandleRobot(uint8_t u8Data)
{
    if (u8Data == CHARGE_PROTO_DATA_ON) {
        s_u8RobotState = 1U;
        if (s_pstcOps->pfnRobotSwitch != NULL) {
            s_pstcOps->pfnRobotSwitch(1U);
        }
    } else if (u8Data == CHARGE_PROTO_DATA_OFF) {
        s_u8RobotState = 0U;
        if (s_pstcOps->pfnRobotSwitch != NULL) {
            s_pstcOps->pfnRobotSwitch(0U);
        }
    } else if (u8Data != CHARGE_PROTO_DATA_QUERY) {
        return;     /* 未定义的 DATA：忽略 */
    }
    ChargeProto_SendFrame(CHARGE_PROTO_RPL_ROBOT, s_u8RobotState);
}

static void ChargeProto_HandleEvse(uint8_t u8Data)
{
    uint8_t u8Acked = 1U;

    if (u8Data == CHARGE_PROTO_DATA_ON) {
        s_u8EvseState = 1U;
        if (s_pstcOps->pfnEvseSwitch != NULL) {
            u8Acked = s_pstcOps->pfnEvseSwitch(1U);
        }
    } else if (u8Data == CHARGE_PROTO_DATA_OFF) {
        s_u8EvseState = 0U;
        if (s_pstcOps->pfnEvseSwitch != NULL) {
            u8Acked = s_pstcOps->pfnEvseSwitch(0U);
        }
    } else if (u8Data != CHARGE_PROTO_DATA_QUERY) {
        return;     /* 未定义的 DATA：忽略 */
    }

    if (u8Acked == 0U) {
        /* 1s 内没收到从机回帧：只回一个 0xFF */
        uint8_t u8Fail = 0xFFU;
        if (s_pstcOps->pfnTx != NULL) {
            s_pstcOps->pfnTx(&u8Fail, 1U);
        }
        return;
    }

    ChargeProto_SendFrame(CHARGE_PROTO_RPL_EVSE, s_u8EvseState);
}


void ChargeProto_Init(const charge_proto_ops_t *pstcOps)
{
    s_pstcOps = pstcOps;
    s_enState = FRAME_STATE_HDR0;
    s_u8RobotState = 0U;
    s_u8EvseState = 0U;
}

void ChargeProto_Feed(uint8_t u8Byte)
{
    switch (s_enState) {
    case FRAME_STATE_HDR0:
        if (u8Byte == CHARGE_PROTO_HDR0) {
            s_enState = FRAME_STATE_HDR1;
        }
        break;

    case FRAME_STATE_HDR1:
        if (u8Byte == CHARGE_PROTO_HDR1) {
            s_enState = FRAME_STATE_CMD;
        } else if (u8Byte == CHARGE_PROTO_HDR0) {
            /* 连续两个 0x39：把当前字节当作新的帧头 */
            s_enState = FRAME_STATE_HDR1;
        } else {
            s_enState = FRAME_STATE_HDR0;
        }
        break;

    case FRAME_STATE_CMD:
        s_u8Cmd = u8Byte;
        s_enState = FRAME_STATE_DATA;
        break;

    case FRAME_STATE_DATA:
        s_u8Data = u8Byte;
        s_enState = FRAME_STATE_CMD_INV;
        break;

    case FRAME_STATE_CMD_INV:
        s_u8CmdInv = u8Byte;
        s_enState = FRAME_STATE_DATA_INV;
        break;

    case FRAME_STATE_DATA_INV:
    default:
        s_enState = FRAME_STATE_HDR0;
        if ((uint8_t)(s_u8Cmd ^ s_u8CmdInv) != 0xFFU) {
            break;
        }
        if ((uint8_t)(s_u8Data ^ u8Byte) != 0xFFU) {
            break;
        }
        if (s_pstcOps == NULL) {
            break;
        }
        if (s_u8Cmd == CHARGE_PROTO_CMD_ROBOT) {
            ChargeProto_HandleRobot(s_u8Data);
        } else if (s_u8Cmd == CHARGE_PROTO_CMD_EVSE) {
            ChargeProto_HandleEvse(s_u8Data);
        }
        break;
    }
}

