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

/*******************************************************************************
 * Local type definitions ('typedef')
 ******************************************************************************/

/*******************************************************************************
 * Local pre-processor symbols/macros ('#define')
 ******************************************************************************/
#define APP_UART_BAUDRATE           (115200UL)
#define APP_RX_BUF_SIZE              (64U)
#define APP_UART_TX_TIMEOUT          (0xFFFFFFFFUL)
#define APP_RELAY_PULSE_US           (100000UL)
/* Keep the boot self-test pulse short so a debugger halt cannot hold the coil on for long. */
#define APP_SELFTEST_PULSE_US        (30000UL)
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
static void App_RelayPulse(uint16_t u16Pin, uint32_t u32PulseUs);
static void App_IrSendNec(uint8_t u8Command, uint8_t u8CommandInverse);
static void App_UartProcess(void);
static void App_UartWrite(const char *pcText);
static void App_ExecuteCommand(const char *pcCommand);
/*******************************************************************************
 * Local variable definitions ('static')
 ******************************************************************************/
static uint8_t m_au8RxBuf[APP_RX_BUF_SIZE];
static volatile uint8_t m_u8RxHead;
static volatile uint8_t m_u8RxTail;
static uint8_t m_u8DwtAvailable;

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

    /* USART1: TX = PA9, RX = PA8 (both pins are Func_Grp1). */
    GPIO_SetFunc(GPIO_PORT_A, GPIO_PIN_09, GPIO_FUNC_32); // USART1-TX
    GPIO_SetFunc(GPIO_PORT_A, GPIO_PIN_08, GPIO_FUNC_33); // USART1-RX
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
    //Clock Config
    App_ClkCfg();
    //Port Config
    App_PortCfg();
    //USARTx Config
    App_USARTxCfg();
    App_IrqCfg();
    App_DwtCfg();
    /* Register write protected for some required peripherals. */
    LL_PERIPH_WP(LL_PERIPH_ALL);
    /* Power-on self-test: exercise the +CLOSE and -CLOSE relays once.
     * The shorter pulse keeps a debugger halt from holding the coil on for long. */
    App_DelayUs(100000UL);
    App_RelayPulse(GPIO_PIN_02, APP_SELFTEST_PULSE_US);    /* +CLOSE */
    App_RelayPulse(GPIO_PIN_04, APP_SELFTEST_PULSE_US);    /* -CLOSE */
    /* Report readiness only after the self-test pulses have finished. */
    App_UartWrite("READY\r\n");
    for (;;) {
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
static void App_RelayPulse(uint16_t u16Pin, uint32_t u32PulseUs)
{
    GPIO_SetPins(GPIO_PORT_A, u16Pin);
    App_DelayUs(u32PulseUs);
    GPIO_ResetPins(GPIO_PORT_A, u16Pin);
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

static uint8_t App_CommandEquals(const char *pcCommand, const char *pcExpected)
{
    while (*pcExpected != '\0') {
        if (*pcCommand++ != *pcExpected++) {
            return 0U;
        }
    }
    return (*pcCommand == '\0') ? 1U : 0U;
}

static void App_UartWrite(const char *pcText)
{
    uint32_t u32Length = 0UL;

    while (*pcText != '\0') {
        u32Length++;
        pcText++;
    }
    (void)USART_UART_Trans(CM_USART1, pcText - u32Length, u32Length, APP_UART_TX_TIMEOUT);
}

static void App_ExecuteCommand(const char *pcCommand)
{
    if (App_CommandEquals(pcCommand, "FRB OP") != 0U) {
        /* -OPEN first, then +OPEN. */
        App_RelayPulse(GPIO_PIN_03, APP_RELAY_PULSE_US);
        App_RelayPulse(GPIO_PIN_01, APP_RELAY_PULSE_US);
        App_UartWrite("OK FRB OP\r\n");
    } else if (App_CommandEquals(pcCommand, "FRB CLO") != 0U) {
        /* +CLOSE first, then -CLOSE. */
        App_RelayPulse(GPIO_PIN_02, APP_RELAY_PULSE_US);
        App_RelayPulse(GPIO_PIN_04, APP_RELAY_PULSE_US);
        App_UartWrite("OK FRB CLO\r\n");
    } else if (App_CommandEquals(pcCommand, "EVSE OP") != 0U) {
        App_IrSendNec(0x45U, 0xBAU);
        App_UartWrite("OK EVSE OP\r\n");
    } else if (App_CommandEquals(pcCommand, "EVSE CLO") != 0U) {
        App_IrSendNec(0x46U, 0xB9U);
        App_UartWrite("OK EVSE CLO\r\n");
    } else {
        App_UartWrite("ERR: FRB OP,FRB CLO,EVSE OP,EVSE CLO\r\n");
    }
}

/* Commands are ASCII and end in CR or LF:
 * FRB OP, FRB CLO, EVSE OP, EVSE CLO.
 * EVSE OP sends 00 FF 45 BA; EVSE CLO sends 00 FF 46 B9. */
static void App_UartProcess(void)
{
    static char acCommand[16];
    static uint8_t u8Length;
    uint8_t u8Data;

    if (m_u8RxTail == m_u8RxHead) {
        return;
    }
    __disable_irq();
    u8Data = m_au8RxBuf[m_u8RxTail];
    m_u8RxTail = (uint8_t)((m_u8RxTail + 1U) % APP_RX_BUF_SIZE);
    __enable_irq();
    if ((u8Data == '\r') || (u8Data == '\n')) {
        if (u8Length == 0U) {
            return;
        }
        acCommand[u8Length] = '\0';
        u8Length = 0U;
        App_ExecuteCommand(acCommand);
    } else if (u8Length < (sizeof(acCommand) - 1U)) {
        acCommand[u8Length++] = (char)u8Data;
        acCommand[u8Length] = '\0';
        /* Also accept commands sent by tools that do not append CR/LF. */
        if ((App_CommandEquals(acCommand, "FRB OP") != 0U) ||
            (App_CommandEquals(acCommand, "FRB CLO") != 0U) ||
            (App_CommandEquals(acCommand, "EVSE OP") != 0U) ||
            (App_CommandEquals(acCommand, "EVSE CLO") != 0U)) {
            App_ExecuteCommand(acCommand);
            u8Length = 0U;
        }
    } else {
        u8Length = 0U;
        App_UartWrite("ERR: command too long\r\n");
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

/**
 * @}
 */

/**
 * @}
 */

/*******************************************************************************
 * EOF (not truncated)
 ******************************************************************************/
