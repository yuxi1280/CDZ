/**
 *******************************************************************************
 * @file  main.c
 * @brief Main program.
 @verbatim
   Change Logs:
   Date             Author          Notes
   2026-09-20       CDT             First version
 @endverbatim
 *******************************************************************************
 * Copyright (C) 2022-2025, Xiaohua Semiconductor Co., Ltd. All rights reserved.
 *
 * This software component is licensed by XHSC under BSD 3-Clause license
 * (the "License"); You may not use this file except in compliance with the
 * License. You may obtain a copy of the License at:
 *                    opensource.org/licenses/BSD-3-Clause
 *
 *******************************************************************************
 */

/*******************************************************************************
 * Include files
 ******************************************************************************/
#include "main.h"
#include "charge_proto.h"
#include "ir_nec.h"

/*******************************************************************************
 * Local type definitions ('typedef')
 ******************************************************************************/

/*******************************************************************************
 * Local pre-processor symbols/macros ('#define')
 ******************************************************************************/
#define APP_UART_BAUDRATE           (115200UL)
#define APP_RX_BUF_SIZE              (64U)
#define APP_UART_TX_TIMEOUT          (0xFFFFFFFFUL)
/* 充电桩开关后等待从机红外回帧的超时（毫秒） */
#define APP_IR_ACK_TIMEOUT_MS       (1000UL)
/* 调试用：EVSE 开关超时后，在协议层的 FF 之前附加诊断字节。
 * 0 = 关闭（失败只回 FF）；1 = 输出 6 个诊断字节（引导码宽度/位数/边沿数/
 * 原始地址/命令/反码校验结果），仅用于排查回帧问题。 */
#define APP_IR_DEBUG_EDGES             (0U)

/*******************************************************************************
 * Global variable definitions (declared in header file with 'extern')
 ******************************************************************************/

/*******************************************************************************
 * Local function prototypes ('static')
 ******************************************************************************/
/* Configures USARTx. */
static void App_USARTxCfg(void);
static void App_IrqCfg(void);
static void App_DwtCfg(void);
static void App_DelayUs(uint32_t u32Us);
static void App_RelayInitClose(void);
static void App_RelayPulse(uint16_t u16Pin);
static void App_IrSendNec(uint8_t u8Command, uint8_t u8CommandInverse);
static void App_RobotChargeSet(uint8_t u8On);
static uint8_t App_EvseChargeSet(uint8_t u8On);
static void App_UartTxBuf(const uint8_t *pu8Data, uint16_t u16Len);
static void App_SwdtFeed(void);
static void App_UartProcess(void);
/*******************************************************************************
 * Local variable definitions ('static')
 ******************************************************************************/
static uint8_t m_au8RxBuf[APP_RX_BUF_SIZE];
static volatile uint8_t m_u8RxHead;
static volatile uint8_t m_u8RxTail;
static uint8_t m_u8DwtAvailable;

/* 充电协议与硬件的绑定：机器人充电走继电器，充电桩充电走红外 */
static const charge_proto_ops_t m_stcChargeOps = {
    App_RobotChargeSet,
    App_EvseChargeSet,
    App_UartTxBuf,
};

/*******************************************************************************
 * Function implementation - global ('extern') and local ('static')
 ******************************************************************************/
//Clock Config
static void App_ClkCfg(void)
{
    /* Set bus clock div. */
    CLK_SetClockDiv(CLK_BUS_CLK_ALL, (CLK_HCLK_DIV1 | CLK_EXCLK_DIV2 | CLK_PCLK0_DIV1 | CLK_PCLK1_DIV2 | \
                                   CLK_PCLK2_DIV4 | CLK_PCLK3_DIV4 | CLK_PCLK4_DIV2));
    /* sram init include read/write wait cycle setting */
    SRAM_SetWaitCycle(SRAM_SRAM_ALL, SRAM_WAIT_CYCLE1, SRAM_WAIT_CYCLE1);
    SRAM_SetWaitCycle(SRAM_SRAMH, SRAM_WAIT_CYCLE0, SRAM_WAIT_CYCLE0);
    /* flash read wait cycle setting */
    EFM_SetWaitCycle(EFM_WAIT_CYCLE5);
    /* XTAL config */
    stc_clock_xtal_init_t stcXtalInit;
    (void)CLK_XtalStructInit(&stcXtalInit);
    stcXtalInit.u8State = CLK_XTAL_ON;
    stcXtalInit.u8Drv = CLK_XTAL_DRV_HIGH;
    stcXtalInit.u8Mode = CLK_XTAL_MD_OSC;
    stcXtalInit.u8StableTime = CLK_XTAL_STB_2MS;
    (void)CLK_XtalInit(&stcXtalInit);
    /* MPLL config */
    stc_clock_pll_init_t stcMPLLInit;
    (void)CLK_PLLStructInit(&stcMPLLInit);
    stcMPLLInit.PLLCFGR = 0UL;
    stcMPLLInit.PLLCFGR_f.PLLM = (1UL - 1UL);
    stcMPLLInit.PLLCFGR_f.PLLN = (50UL - 1UL);
    stcMPLLInit.PLLCFGR_f.PLLP = (2UL - 1UL);
    stcMPLLInit.PLLCFGR_f.PLLQ = (2UL - 1UL);
    stcMPLLInit.PLLCFGR_f.PLLR = (2UL - 1UL);
    stcMPLLInit.u8PLLState = CLK_PLL_ON;
    stcMPLLInit.PLLCFGR_f.PLLSRC = CLK_PLL_SRC_XTAL;
    (void)CLK_PLLInit(&stcMPLLInit);
    /* 3 cycles for 126MHz ~ 200MHz */
    GPIO_SetReadWaitCycle(GPIO_RD_WAIT3);
    /* Switch driver ability */
    PWC_HighSpeedToHighPerformance();
    /* Set the system clock source */
    CLK_SetSysClockSrc(CLK_SYSCLK_SRC_PLL);
}

//Port Config
static void App_PortCfg(void)
{
    /* GPIO initialize */
    stc_gpio_init_t stcGpioInit;
    /* PH0 set to XTAL-EXT/XTAL-OUT */
    (void)GPIO_StructInit(&stcGpioInit);
    stcGpioInit.u16PinAttr = PIN_ATTR_ANALOG;
    (void)GPIO_Init(GPIO_PORT_H, GPIO_PIN_00, &stcGpioInit);

    /* PH1 set to XTAL-IN */
    (void)GPIO_StructInit(&stcGpioInit);
    stcGpioInit.u16PinAttr = PIN_ATTR_ANALOG;
    (void)GPIO_Init(GPIO_PORT_H, GPIO_PIN_01, &stcGpioInit);

    /* PA1 set to GPIO-Output */
    (void)GPIO_StructInit(&stcGpioInit);
    stcGpioInit.u16PinDir = PIN_DIR_OUT;
    stcGpioInit.u16PinAttr = PIN_ATTR_DIGITAL;
    (void)GPIO_Init(GPIO_PORT_A, GPIO_PIN_01, &stcGpioInit);

    /* PA2 set to GPIO-Output */
    (void)GPIO_StructInit(&stcGpioInit);
    stcGpioInit.u16PinDir = PIN_DIR_OUT;
    stcGpioInit.u16PinAttr = PIN_ATTR_DIGITAL;
    (void)GPIO_Init(GPIO_PORT_A, GPIO_PIN_02, &stcGpioInit);

    /* PA3 set to GPIO-Output */
    (void)GPIO_StructInit(&stcGpioInit);
    stcGpioInit.u16PinDir = PIN_DIR_OUT;
    stcGpioInit.u16PinAttr = PIN_ATTR_DIGITAL;
    (void)GPIO_Init(GPIO_PORT_A, GPIO_PIN_03, &stcGpioInit);

    /* PA4 set to GPIO-Output */
    (void)GPIO_StructInit(&stcGpioInit);
    stcGpioInit.u16PinDir = PIN_DIR_OUT;
    stcGpioInit.u16PinAttr = PIN_ATTR_DIGITAL;
    (void)GPIO_Init(GPIO_PORT_A, GPIO_PIN_04, &stcGpioInit);
    /* Keep both latching-relay drivers inactive during startup. */
    GPIO_ResetPins(GPIO_PORT_A, GPIO_PIN_01 | GPIO_PIN_02 | GPIO_PIN_03 | GPIO_PIN_04);

    /* PB9 (IR_OUT) set to GPIO-Output. */
    (void)GPIO_StructInit(&stcGpioInit);
    stcGpioInit.u16PinDir = PIN_DIR_OUT;
    stcGpioInit.u16PinAttr = PIN_ATTR_DIGITAL;
    (void)GPIO_Init(GPIO_PORT_B, GPIO_PIN_09, &stcGpioInit);
    GPIO_ResetPins(GPIO_PORT_B, GPIO_PIN_09);

    GPIO_SetFunc(GPIO_PORT_A,GPIO_PIN_11,GPIO_FUNC_32);//USART1-TX

    GPIO_SetFunc(GPIO_PORT_A,GPIO_PIN_12,GPIO_FUNC_33);//USART1-RX

}


/**
 * @brief  Main function of the project
 * @param  None
 * @retval int32_t return value, if needed
 */
int32_t main(void)
{
    /* Register write unprotected for some required peripherals. */
    LL_PERIPH_WE(LL_PERIPH_ALL);
    /* 调试器停住内核时暂停 SWDT 计数，避免下载/调试期间被看门狗复位 */
    SET_REG32_BIT(CM_DBGC->MCUSTPCTL, DBGC_MCUSTPCTL_SWDTSTP);
    //Clock Config
    App_ClkCfg();
    /* 切到 PLL 后刷新 SystemCoreClock，保证 DWT 微秒级 NEC 时序准确。 */
    SystemCoreClockUpdate();
    //Port Config
    App_PortCfg();
    //USARTx Config
    App_USARTxCfg();
    App_IrqCfg();
    App_DwtCfg();
    /* PB8 红外接收（TMRA_4 通道 3 捕获，INT084） */
    IrNec_RxInit();
    /* Register write protected for some required peripherals. */
    LL_PERIPH_WP(LL_PERIPH_ALL);
    /* 上电先把磁保继电器全部置为关闭。 */
    App_RelayInitClose();
    /* 串口协议：39 93 CMD DATA ~CMD ~DATA（见 charge_proto.h）。 */
    ChargeProto_Init(&m_stcChargeOps);
    for (;;) {
        /* 喂狗：主循环持续刷新 SWDT（超时约 2~6.5s 触发复位） */
        App_SwdtFeed();
        App_UartProcess();
    }
}


//USARTx Config
static void App_USARTxCfg(void)
{
    stc_usart_uart_init_t stcUartInit;

    /* Enable USART1 clock */
    FCG_Fcg1PeriphClockCmd(FCG1_PERIPH_USART1, ENABLE);
    /************************* Configure USART1***************************/
    USART_DeInit(CM_USART1);
    (void)USART_UART_StructInit(&stcUartInit);
    stcUartInit.u32ClockSrc = USART_CLK_SRC_INTERNCLK;
    stcUartInit.u32ClockDiv = USART_CLK_DIV1;
    stcUartInit.u32CKOutput = USART_CK_OUTPUT_DISABLE;
    stcUartInit.u32Baudrate = APP_UART_BAUDRATE;
    stcUartInit.u32DataWidth = USART_DATA_WIDTH_8BIT;
    stcUartInit.u32StopBit = USART_STOPBIT_1BIT;
    stcUartInit.u32Parity = USART_PARITY_NONE;
    stcUartInit.u32OverSampleBit = USART_OVER_SAMPLE_16BIT;
    stcUartInit.u32FirstBit = USART_FIRST_BIT_LSB;
    stcUartInit.u32StartBitPolarity = USART_START_BIT_FALLING;
    /* Match the verified uart_test configuration (this selects no CTS gating). */
    stcUartInit.u32HWFlowControl = USART_HW_FLOWCTRL_RTS;
    if (LL_OK != USART_UART_Init(CM_USART1, &stcUartInit, NULL)) {
        for (;;) {
        }
    }
    /* Same receive-interrupt mode as the verified uart_test project. */
    USART_FuncCmd(CM_USART1, (USART_TX | USART_RX | USART_INT_RX), ENABLE);
}

static void App_IrqCfg(void)
{
    (void)INTC_ShareIrqCmd(INT_SRC_USART1_RI, ENABLE);
    (void)INTC_ShareIrqCmd(INT_SRC_USART1_EI, ENABLE);
    NVIC_ClearPendingIRQ(INT136_IRQn);
    NVIC_SetPriority(INT136_IRQn, 2U);
    NVIC_EnableIRQ(INT136_IRQn);
}

/* Use the Cortex-M4 cycle counter for the sub-millisecond NEC timings. */
static void App_DwtCfg(void)
{
    volatile uint32_t u32Probe;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0UL;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    for (u32Probe = 0UL; u32Probe < 32UL; u32Probe++) {
        __NOP();
    }
    /* Some production HC32 configurations do not implement/run CYCCNT.
     * Detect that case so NEC transmission cannot wait forever. */
    m_u8DwtAvailable = (DWT->CYCCNT != 0UL) ? 1U : 0U;
}

static void App_DelayUs(uint32_t u32Us)
{
    if (m_u8DwtAvailable != 0U) {
        uint32_t u32Start = DWT->CYCCNT;
        uint32_t u32Cycles = (SystemCoreClock / 1000000UL) * u32Us;

        while ((DWT->CYCCNT - u32Start) < u32Cycles) {
        }
    } else {
        /* Cortex-M4 SUBS/BNE loop is approximately three core cycles.
         * This fallback keeps the IR carrier close to 38 kHz and, most
         * importantly, always completes without relying on trace hardware. */
        uint32_t u32Loops = (SystemCoreClock / 3000000UL) * u32Us;

        __asm volatile (
            "1: subs %0, #1\n"
            "bne 1b\n"
            : "+r" (u32Loops)
            :
            : "cc");
    }
}

/* The two inputs of each CN8023A drive a latching relay coil.  A short pulse
 * changes its state; leaving an input high would unnecessarily heat the coil. */
static void App_RelayPulse(uint16_t u16Pin)
{
    GPIO_SetPins(GPIO_PORT_A, u16Pin);
    App_DelayUs(100000UL);
    GPIO_ResetPins(GPIO_PORT_A, u16Pin);
}

/* 开机默认状态：两路磁保继电器关闭，即 +CLOSE 脉冲后再给 -CLOSE 脉冲。 */
static void App_RelayInitClose(void)
{
    App_RelayPulse(GPIO_PIN_02);
    App_RelayPulse(GPIO_PIN_04);
}

static void App_IrCarrier(uint32_t u32Us)
{
    while (u32Us >= 26UL) {
        GPIO_SetPins(GPIO_PORT_B, GPIO_PIN_09);
        App_DelayUs(13UL);
        GPIO_ResetPins(GPIO_PORT_B, GPIO_PIN_09);
        App_DelayUs(13UL);
        u32Us -= 26UL;
    }
    GPIO_ResetPins(GPIO_PORT_B, GPIO_PIN_09);
}

static void App_IrSendBit(uint8_t u8Bit)
{
    App_IrCarrier(560UL);
    App_DelayUs((u8Bit != 0U) ? 1690UL : 560UL);
}

/* NEC: address 0x00, inverse address 0xFF, command, inverse command.
 * NEC transmits each byte least-significant bit first. */
static void App_IrSendNec(uint8_t u8Command, uint8_t u8CommandInverse)
{
    uint8_t au8Data[4] = {0x00U, 0xFFU, u8Command, u8CommandInverse};
    uint8_t u8Byte;
    uint8_t u8Bit;

    App_IrCarrier(9000UL);
    App_DelayUs(4500UL);
    for (u8Byte = 0U; u8Byte < 4U; u8Byte++) {
        for (u8Bit = 0U; u8Bit < 8U; u8Bit++) {
            App_IrSendBit((au8Data[u8Byte] >> u8Bit) & 0x01U);
        }
    }
    App_IrCarrier(560UL);
}

/* 机器人充电：开 = FRB OP（-OPEN 脉冲后 +OPEN），关 = FRB CLO（+CLOSE 后 -CLOSE）。 */
static void App_RobotChargeSet(uint8_t u8On)
{
    if (u8On != 0U) {
        App_RelayPulse(GPIO_PIN_03);
        App_RelayPulse(GPIO_PIN_01);
    } else {
        App_RelayPulse(GPIO_PIN_02);
        App_RelayPulse(GPIO_PIN_04);
    }
}

/* 充电桩充电：开 = 红外 00 FF 45 BA（EVSE OP），关 = 红外 00 FF 46 B9（EVSE CLO）。
 * 发完等从机回帧（1s）：收到返回 1；超时返回 0。 */
static uint8_t App_EvseChargeSet(uint8_t u8On)
{
    ir_nec_frame_t stcFrame;
    uint8_t u8Command = (u8On != 0U) ? 0x45U : 0x46U;
    uint8_t u8CommandInv = (u8On != 0U) ? 0xBAU : 0xB9U;
    uint32_t u32Start;
    uint32_t u32Limit;
    uint32_t u32TxEnd;
#if (APP_IR_DEBUG_EDGES == 1U)
    uint32_t u32EdgeStart;
#endif

    if (m_u8DwtAvailable == 0U) {
        /* 没有 DWT 就无法测时等待回帧，退化为直接发送。 */
        App_IrSendNec(u8Command, u8CommandInv);
        return 1U;
    }

    IrNec_RxFlush();
    App_IrSendNec(u8Command, u8CommandInv);
    u32TxEnd = DWT->CYCCNT;
    /* 发射期间接收头可能自拾取自己的载波，解码器会停在半帧状态；
     * 若不复位，从机回帧的引导码下降沿会被当成半帧里的一个普通边沿，
     * 回帧就永远解不出来。发射结束后强制回到 IDLE。 */
    IrNec_RxFlush();
#if (APP_IR_DEBUG_EDGES == 1U)
    u32EdgeStart = IrNec_GetEdgeCount();
#endif
    u32Start = u32TxEnd;
    u32Limit = (SystemCoreClock / 1000UL) * APP_IR_ACK_TIMEOUT_MS;

    while ((DWT->CYCCNT - u32Start) < u32Limit) {
        if (IrNec_GetFrame(&stcFrame) != 0U) {
            /* 只认发射结束之后才解完的帧：本机发射时接收头可能自拾取，
             * 那种帧在发射结束前就解完了，不能算从机回帧。 */
            if ((int32_t)(stcFrame.u32Cycles - u32TxEnd) > 0) {
                /* 兼容两种回帧字节序：
                 *   标准 NEC：addr=0x00, cmd=下发命令
                 *   旧从机固件（16 位字段低字节先发）：addr=0xFF, cmd=~下发命令 */
                if (((stcFrame.addr == 0x00U) && (stcFrame.cmd == u8Command)) ||
                    ((stcFrame.addr == 0xFFU) && (stcFrame.cmd == (uint8_t)(~u8Command)))) {
                    return 1U;
                }
            }
        }
    }

#if (APP_IR_DEBUG_EDGES == 1U)
    {
        uint32_t u32Edges = IrNec_GetEdgeCount() - u32EdgeStart;
        uint16_t u16MarkUs;
        uint16_t u16SpaceUs;
        uint8_t u8Bits;
        uint8_t u8LastAddr;
        uint8_t u8LastCmd;
        uint8_t u8LastOk;
        uint8_t au8Dbg[7];

        IrNec_GetDebug(&u16MarkUs, &u16SpaceUs, &u8Bits,
                       &u8LastAddr, &u8LastCmd, &u8LastOk);
        au8Dbg[0] = (uint8_t)((u16MarkUs + 500U) / 1000U);
        au8Dbg[1] = (uint8_t)((u16SpaceUs + 500U) / 1000U);
        au8Dbg[2] = u8Bits;
        au8Dbg[3] = (u32Edges > 0xFFU) ? 0xFFU : (uint8_t)u32Edges;
        au8Dbg[4] = u8LastAddr;
        au8Dbg[5] = u8LastCmd;
        au8Dbg[6] = u8LastOk;
        App_UartTxBuf(au8Dbg, 7U);
    }
#endif
    return 0U;
}

static void App_UartTxBuf(const uint8_t *pu8Data, uint16_t u16Len)
{
    (void)USART_UART_Trans(CM_USART1, pu8Data, u16Len, APP_UART_TX_TIMEOUT);
}

/* 喂 SWDT：按手册要求先写 0x0123 再写 0x3210（不需要 swdt 驱动文件）。 */
static void App_SwdtFeed(void)
{
    CM_SWDT->RR = 0x0123UL;
    CM_SWDT->RR = 0x3210UL;
}

/* 把接收中断缓冲的字节全部喂给协议解析器。
 * 解析器执行动作时可能阻塞（继电器约 200ms、红外约 68ms），
 * 期间新到的字节由接收中断继续缓存。 */
static void App_UartProcess(void)
{
    uint8_t u8Data;

    while (m_u8RxTail != m_u8RxHead) {
        __disable_irq();
        u8Data = m_au8RxBuf[m_u8RxTail];
        m_u8RxTail = (uint8_t)((m_u8RxTail + 1U) % APP_RX_BUF_SIZE);
        __enable_irq();
        /* 连续排队的命令可能累计阻塞超过看门狗周期，逐条喂狗 */
        App_SwdtFeed();
        ChargeProto_Feed(u8Data);
    }
}

/* USART1 receive callback used by the HC32 shared interrupt dispatcher. */
void USART1_RxFull_IrqHandler(void)
{
    uint8_t u8Data = (uint8_t)(USART_ReadData(CM_USART1) & 0xFFU);
    uint8_t u8Next = (uint8_t)((m_u8RxHead + 1U) % APP_RX_BUF_SIZE);

    if (u8Next != m_u8RxTail) {
        m_au8RxBuf[m_u8RxHead] = u8Data;
        m_u8RxHead = u8Next;
    }
}

void USART1_RxError_IrqHandler(void)
{
    (void)USART_ReadData(CM_USART1);
    USART_ClearStatus(CM_USART1, (USART_FLAG_OVERRUN | USART_FLAG_FRAME_ERR | USART_FLAG_PARITY_ERR));
}

/* ---- 故障保护 ----
 * 发生 HardFault 时先把 CFSR/HFSR 打印出来再复位，避免整机静默死机、
 * 只能断电恢复。CFSR 可以区分总线错误、用法错误（非对齐/除零）和取指错误。 */
static void App_FaultPutChar(char cChar)
{
    while ((CM_USART1->SR & USART_SR_TXE) == 0U) {
    }
    CM_USART1->TDR = (uint16_t)(uint8_t)cChar;
}

static void App_FaultPutStr(const char *pcText)
{
    while (*pcText != '\0') {
        App_FaultPutChar(*pcText);
        pcText++;
    }
}

static void App_FaultPutHex32(uint32_t u32Val)
{
    static const char acHex[] = "0123456789ABCDEF";
    int8_t i8Shift;

    for (i8Shift = 28; i8Shift >= 0; i8Shift -= 4) {
        App_FaultPutChar(acHex[(u32Val >> (uint32_t)i8Shift) & 0x0FU]);
    }
}

void HardFault_Handler(void)
{
    App_FaultPutStr("\r\nFAULT CFSR=0x");
    App_FaultPutHex32(SCB->CFSR);
    App_FaultPutStr(" HFSR=0x");
    App_FaultPutHex32(SCB->HFSR);
    App_FaultPutStr("\r\n");
    NVIC_SystemReset();
    for (;;) {
    }
}

/**
 * @}
 */

/**
 * @}
 */

/*******************************************************************************
 * EOF (not truncated)
 ******************************************************************************/
