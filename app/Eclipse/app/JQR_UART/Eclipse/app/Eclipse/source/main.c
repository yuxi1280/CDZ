/**
 *******************************************************************************
 * @file  main.c
 * @brief 主程序。
 @verbatim
   Change Logs:
   Date             Author          Notes
   2026-07-31       CDT             First version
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
 * 包含文件
 ******************************************************************************/
#include "main.h"
#include "bsp_ir.h"
#include "bsp_relay.h"

/*******************************************************************************
 * 本地类型定义 ('typedef')
 ******************************************************************************/

/*******************************************************************************
 * 本地预处理符号/宏 ('#define')
 ******************************************************************************/
/* 上电自检：上电时给每只继电器线圈通电一次，独立于红外路径和 DWT 周期计数器。
 * 这样可以把"继电器驱动硬件/GPIO 正常吗？"和"IR 解码出帧了吗？"分开排查。
 * 硬件验证完毕后置 0 可关闭上电咔嗒声。当前置 1 用于诊断继电器驱动路径。
 * 若自检引起掉电复位循环（反复开机哔声 + 继电器不停跳），说明 24V 线圈
 * 拉低了 3.3V 电源 -> 电源硬件问题。*/
#define RELAY_SELFTEST_ON_BOOT      (1U)

/*******************************************************************************
 * 全局变量定义（在头文件中以 'extern' 声明）
 ******************************************************************************/

/*******************************************************************************
 * 本地函数原型 ('static')
 ******************************************************************************/
#if (RELAY_SELFTEST_ON_BOOT == 1U)
static void App_RelaySelfTest(void);
#endif
static void App_RelayPinsInitLow(void);
static void App_BootMarker(void);
static void App_Uart1Init(void);
static void App_Uart1PutChar(uint8_t u8Char);
static void App_Uart1PutStr(const char *pcStr);
static void App_Uart1PutHex16(uint16_t u16Val);
/*******************************************************************************
 * 本地变量定义 ('static')
 ******************************************************************************/

/*******************************************************************************
 * 函数实现 - 全局 ('extern') 与本地 ('static')
 ******************************************************************************/
//时钟配置
static void App_ClkCfg(void)
{
    /* 设置总线时钟分频 */
    CLK_SetClockDiv(CLK_BUS_CLK_ALL, (CLK_HCLK_DIV1 | CLK_EXCLK_DIV2 | CLK_PCLK0_DIV1 | CLK_PCLK1_DIV2 | \
                                   CLK_PCLK2_DIV4 | CLK_PCLK3_DIV4 | CLK_PCLK4_DIV2));
    /* SRAM 初始化，含读写等待周期设置 */
    SRAM_SetWaitCycle(SRAM_SRAM_ALL, SRAM_WAIT_CYCLE1, SRAM_WAIT_CYCLE1);
    SRAM_SetWaitCycle(SRAM_SRAMH, SRAM_WAIT_CYCLE0, SRAM_WAIT_CYCLE0);
    /* Flash 读等待周期设置 */
    EFM_SetWaitCycle(EFM_WAIT_CYCLE5);
    /* XTAL 配置 */
    stc_clock_xtal_init_t stcXtalInit;
    (void)CLK_XtalStructInit(&stcXtalInit);
    stcXtalInit.u8State = CLK_XTAL_ON;
    stcXtalInit.u8Drv = CLK_XTAL_DRV_HIGH;
    stcXtalInit.u8Mode = CLK_XTAL_MD_OSC;
    stcXtalInit.u8StableTime = CLK_XTAL_STB_2MS;
    (void)CLK_XtalInit(&stcXtalInit);
    /* MPLL 配置 */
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
    /* 126MHz ~ 200MHz 用 3 个等待周期 */
    GPIO_SetReadWaitCycle(GPIO_RD_WAIT3);
    /* 切换驱动能力 */
    PWC_HighSpeedToHighPerformance();
    /* 设置系统时钟源 */
    CLK_SetSysClockSrc(CLK_SYSCLK_SRC_PLL);
}

//端口配置
static void App_PortCfg(void)
{
    /* GPIO 初始化 */
    stc_gpio_init_t stcGpioInit;
    /* PH0 设为 XTAL-EXT/XTAL-OUT */
    (void)GPIO_StructInit(&stcGpioInit);
    stcGpioInit.u16PinAttr = PIN_ATTR_ANALOG;
    (void)GPIO_Init(GPIO_PORT_H, GPIO_PIN_00, &stcGpioInit);

    /* PH1 设为 XTAL-IN */
    (void)GPIO_StructInit(&stcGpioInit);
    stcGpioInit.u16PinAttr = PIN_ATTR_ANALOG;
    (void)GPIO_Init(GPIO_PORT_H, GPIO_PIN_01, &stcGpioInit);

    /* PA3 设为 GPIO 输出 */
    (void)GPIO_StructInit(&stcGpioInit);
    stcGpioInit.u16PinDir = PIN_DIR_OUT;
    stcGpioInit.u16PinAttr = PIN_ATTR_DIGITAL;
    (void)GPIO_Init(GPIO_PORT_A, GPIO_PIN_03, &stcGpioInit);

    /* PA4 设为 GPIO 输出 */
    (void)GPIO_StructInit(&stcGpioInit);
    stcGpioInit.u16PinDir = PIN_DIR_OUT;
    stcGpioInit.u16PinAttr = PIN_ATTR_DIGITAL;
    (void)GPIO_Init(GPIO_PORT_A, GPIO_PIN_04, &stcGpioInit);

    /* PB0 设为 ADC12-IN8 */
    (void)GPIO_StructInit(&stcGpioInit);
    stcGpioInit.u16PinAttr = PIN_ATTR_ANALOG;
    (void)GPIO_Init(GPIO_PORT_B, GPIO_PIN_00, &stcGpioInit);

    /* PB5 设为 GPIO 输出 */
    (void)GPIO_StructInit(&stcGpioInit);
    stcGpioInit.u16PinDir = PIN_DIR_OUT;
    stcGpioInit.u16PinAttr = PIN_ATTR_DIGITAL;
    (void)GPIO_Init(GPIO_PORT_B, GPIO_PIN_05, &stcGpioInit);

    /* PB6 设为 GPIO 输出 */
    (void)GPIO_StructInit(&stcGpioInit);
    stcGpioInit.u16PinDir = PIN_DIR_OUT;
    stcGpioInit.u16PinAttr = PIN_ATTR_DIGITAL;
    (void)GPIO_Init(GPIO_PORT_B, GPIO_PIN_06, &stcGpioInit);

    /* PB8 设为 GPIO 输入 + EXINT 输入（红外接收头 DYWH-IRM-3638J16）。
     * u16ExtInt = PIN_EXTINT_ON 置位 PCR INTE 位，把 PB8 路由到 EIRQ8
     * 检测器。没有这个位，IR_Init() 里的 EIRQCR8 边沿配置 + NVIC 使能
     * 虽然都挂上了，但 PB8 的信号根本到不了检测器，EXINT8 中断永远不
     * 触发。这是 PCR 字段 -> 必须在 LL_PERIPH_WP 之前做（即在这里的
     * App_PortCfg），不能放在 IR_Init()。*/
    (void)GPIO_StructInit(&stcGpioInit);
    stcGpioInit.u16PinAttr = PIN_ATTR_DIGITAL;
    stcGpioInit.u16ExtInt = PIN_EXTINT_ON;
    (void)GPIO_Init(GPIO_PORT_B, GPIO_PIN_08, &stcGpioInit);

    /* PA6 设为 GPIO 输出（FMQ_OUT / Q1 栅极）：用作开机标志。
     * 默认拉低，使 Q1 保持关断。*/
    (void)GPIO_StructInit(&stcGpioInit);
    stcGpioInit.u16PinDir = PIN_DIR_OUT;
    stcGpioInit.u16PinAttr = PIN_ATTR_DIGITAL;
    (void)GPIO_Init(GPIO_PORT_A, GPIO_PIN_06, &stcGpioInit);
    GPIO_ResetPins(GPIO_PORT_A, GPIO_PIN_06);

    GPIO_SetFunc(GPIO_PORT_A,GPIO_PIN_11,GPIO_FUNC_33);//USART1-RX

    GPIO_SetFunc(GPIO_PORT_A,GPIO_PIN_12,GPIO_FUNC_32);//USART1-TX

    GPIO_SetFunc(GPIO_PORT_B,GPIO_PIN_09,GPIO_FUNC_4);//TIMA-4-PWM4

}

/**
 * @brief  在最早时刻强制四路继电器驱动引脚（PA3/PA4/PB5/PB6）输出低。
 *         在时钟配置之前调用，这样即使后续某步（如时钟配置）挂死，
 *         PA3 也不会在上电时卡在高电平。
 * @note   需要 LL_PERIPH_WE(LL_PERIPH_GPIO)（GPIO PCR 写必须解锁）。
 *         不依赖 DWT / 不依赖延时 -> 任何时钟下都能工作。
 * @param  无
 * @retval 无
 */
static void App_RelayPinsInitLow(void)
{
    stc_gpio_init_t stcGpioInit;
    (void)GPIO_StructInit(&stcGpioInit);
    stcGpioInit.u16PinDir  = PIN_DIR_OUT;
    stcGpioInit.u16PinAttr = PIN_ATTR_DIGITAL;
    (void)GPIO_Init(GPIO_PORT_A, GPIO_PIN_03, &stcGpioInit);  /* PA3 */
    (void)GPIO_Init(GPIO_PORT_A, GPIO_PIN_04, &stcGpioInit);  /* PA4 */
    (void)GPIO_Init(GPIO_PORT_B, GPIO_PIN_05, &stcGpioInit);  /* PB5 */
    (void)GPIO_Init(GPIO_PORT_B, GPIO_PIN_06, &stcGpioInit);  /* PB6 */
    GPIO_ResetPins(GPIO_PORT_A, GPIO_PIN_03);
    GPIO_ResetPins(GPIO_PORT_A, GPIO_PIN_04);
    GPIO_ResetPins(GPIO_PORT_B, GPIO_PIN_05);
    GPIO_ResetPins(GPIO_PORT_B, GPIO_PIN_06);
}

/**
 * @brief  在 PA6（FMQ_OUT -> Q1 栅极 -> 蜂鸣器/负载）上脉冲一次，
 *         作为可听标志，证明本固件确实在芯片上运行。
 *         PA6 在 App_PortCfg() 中配为输出。使用 POSR/PORR（不受写保护），
 *         故在 LL_PERIPH_WP 之后仍可工作。
 * @param  无
 * @retval 无
 */
static void App_BootMarker(void)
{
    GPIO_SetPins(GPIO_PORT_A, GPIO_PIN_06);   /* PA6 = 1（蜂鸣器开）*/
    DDL_DelayMS(80U);                         /* 短哔 */
    GPIO_ResetPins(GPIO_PORT_A, GPIO_PIN_06); /* PA6 = 0（蜂鸣器关）*/
}


#if (RELAY_SELFTEST_ON_BOOT == 1U)
/**
 * @brief  上电继电器自检。
 *         用裸 GPIO + DDL_DelayMS 在两片 CN8023A 驱动器上依次脉冲
 *         OPEN -> CLOSE -> OPEN，不依赖 IR 解码器或 DWT 周期计数器。
 *         自检完继电器保持打开（最后一段是 SET）。
 *         预期：上电时三声咔嗒（开-关-开）。
 *         - 完全没声 -> 继电器驱动硬件 / 24V 电源 / 接线问题。
 *         - 有咔嗒声 -> 驱动正常；若遥控仍无反应，问题在 IR 解码路径。
 * @param  无
 * @retval 无
 */
static void App_RelaySelfTest(void)
{
    /* 所有 CN8023A 输入拉低 => 输出高阻 */
    GPIO_ResetPins(GPIO_PORT_A, GPIO_PIN_03);   /* PA3 */
    GPIO_ResetPins(GPIO_PORT_A, GPIO_PIN_04);   /* PA4 */
    GPIO_ResetPins(GPIO_PORT_B, GPIO_PIN_05);   /* PB5 */
    GPIO_ResetPins(GPIO_PORT_B, GPIO_PIN_06);   /* PB6 */

    /* OPEN（SET）：U5(PA3/PA4) 和 U6(PB6/PB5) 均 INA=1, INB=0 */
    GPIO_ResetPins(GPIO_PORT_A, GPIO_PIN_04);   /* PA4 = 0 */
    GPIO_ResetPins(GPIO_PORT_B, GPIO_PIN_05);   /* PB5 = 0 */
    GPIO_SetPins  (GPIO_PORT_A, GPIO_PIN_03);   /* PA3 = 1 */
    GPIO_SetPins  (GPIO_PORT_B, GPIO_PIN_06);   /* PB6 = 1 */
    DDL_DelayMS(200U);
    GPIO_ResetPins(GPIO_PORT_A, GPIO_PIN_03);   /* 释放 */
    GPIO_ResetPins(GPIO_PORT_B, GPIO_PIN_06);
    DDL_DelayMS(500U);

    /* CLOSE（RESET）：U5(PA3/PA4) 和 U6(PB6/PB5) 均 INA=0, INB=1 */
    GPIO_ResetPins(GPIO_PORT_A, GPIO_PIN_03);   /* PA3 = 0 */
    GPIO_ResetPins(GPIO_PORT_B, GPIO_PIN_06);   /* PB6 = 0 */
    GPIO_SetPins  (GPIO_PORT_A, GPIO_PIN_04);   /* PA4 = 1 */
    GPIO_SetPins  (GPIO_PORT_B, GPIO_PIN_05);   /* PB5 = 1 */
    DDL_DelayMS(200U);
    GPIO_ResetPins(GPIO_PORT_A, GPIO_PIN_04);   /* 释放 */
    GPIO_ResetPins(GPIO_PORT_B, GPIO_PIN_05);
    DDL_DelayMS(500U);

    /* 再次 OPEN（SET）：自检完保持打开 */
    GPIO_ResetPins(GPIO_PORT_A, GPIO_PIN_04);   /* PA4 = 0 */
    GPIO_ResetPins(GPIO_PORT_B, GPIO_PIN_05);   /* PB5 = 0 */
    GPIO_SetPins  (GPIO_PORT_A, GPIO_PIN_03);   /* PA3 = 1 */
    GPIO_SetPins  (GPIO_PORT_B, GPIO_PIN_06);   /* PB6 = 1 */
    DDL_DelayMS(200U);
    GPIO_ResetPins(GPIO_PORT_A, GPIO_PIN_03);   /* 释放 */
    GPIO_ResetPins(GPIO_PORT_B, GPIO_PIN_06);
}
#endif

/**
 * @brief  初始化 USART1（PA12=TX, PA11=RX），115200-8N1，用于调试输出。
 *         PA11/PA12 引脚复用（GPIO_FUNC_33 / GPIO_FUNC_32）在 App_PortCfg() 设置。
 *         因本驱动树不含 hc32_ll_usart.h，故用直接寄存器访问。HC32F460
 *         USART 没有 UE（USART 使能）位 —— 在 CR1 中置 TE+RE 即开启外设。
 * @note   USART1 功能时钟 = PCLK1 = HCLK/2 = 100MHz（App_ClkCfg 中 CLK_PCLK1_DIV2）。
 *         115200 @ 100MHz、16 倍过采样（OVER8=0）的 BRR：
 *           分频数  = 100e6 / (16 * 115200) = 54.253
 *           INTEGER = 54  (0x36)        FRACTION = round(0.253*128) = 32 (0x20)
 *           BRR     = (54 << 8) | 32 = 0x3620   -> 实际波特率 115207（误差 0.006%）
 *           若输出乱码，多半时钟其实是 PCLK0=200MHz：
 *           用 BRR = 0x6C40（分频数 108.5 -> INTEGER=0x6C, FRACTION=0x40）。
 *         必须在 LL_PERIPH_WP 之前调用（FCG1 时钟门控写受写保护），
 *         且在 App_PortCfg 之后（引脚必须先复用好）。
 * @param  无
 * @retval 无
 */
static void App_Uart1Init(void)
{
    /* 使能 USART1 功能时钟（FCG1 组）。GPIOA 时钟已开，
     * PA11/PA12 已在 App_PortCfg() 复用到 USART1。*/
    FCG_Fcg1PeriphClockCmd(FCG1_PERIPH_USART1, ENABLE);

    /* 配置期间先关 USART。HC32F460 USART 没有 UE 位，
     * 清 CR1 中的 TE+RE 即为关闭外设。*/
    CM_USART1->CR1 = 0U;
    CM_USART1->CR2 = 0U;   /* 1 停止位（STOP=00），无 CLKEN，无 LINEN */
    CM_USART1->CR3 = 0U;   /* 无 CTSE/RTSE/SCEN */

    /* 8N1：M=0（8 数据位）且 PCE=0（无校验）-> CR1=0 已满足。
     * 波特率 115200 @ PCLK1=100MHz、16 倍过采样。*/
    CM_USART1->BRR = 0x3620U;

    /* 打开发送器 + 接收器 —— 这就是在 HC32F460 上使能 USART。*/
    CM_USART1->CR1 = (USART_CR1_TE | USART_CR1_RE);
}

/**
 * @brief  经 USART1 发送一个字节（阻塞至 TXE 置位）。
 * @param  u8Char: 要发送的字节
 * @retval 无
 */
static void App_Uart1PutChar(uint8_t u8Char)
{
    /* 等待发送数据寄存器为空（TXE=1）。*/
    while ((CM_USART1->SR & USART_SR_TXE) == 0U) {
        ;
    }
    CM_USART1->TDR = (uint16_t)u8Char;
}

/**
 * @brief  经 USART1 发送一个 NUL 结尾字符串。
 * @param  pcStr: 要发送的字符串（必须 NUL 结尾）
 * @retval 无
 */
static void App_Uart1PutStr(const char *pcStr)
{
    while (*pcStr != '\0') {
        App_Uart1PutChar((uint8_t)*pcStr);
        pcStr++;
    }
}

/**
 * @brief  经 USART1 以 "0xXXXX"（4 位大写十六进制）形式发送一个 16 位值。
 * @param  u16Val: 要发送的值
 * @retval 无
 */
static void App_Uart1PutHex16(uint16_t u16Val)
{
    static const char acHex[] = "0123456789ABCDEF";
    App_Uart1PutChar('0');
    App_Uart1PutChar('x');
    for (int8_t iShift = 12; iShift >= 0; iShift -= 4) {
        App_Uart1PutChar((uint8_t)acHex[(u16Val >> iShift) & 0x0FU]);
    }
}

/**
 * @brief  工程主函数
 * @param  无
 * @retval int 返回值（如需要）
 */
int main(void)
{
    /* 对部分所需外设解除寄存器写保护。*/
    LL_PERIPH_WE(LL_PERIPH_ALL);

    /* 在任何其它操作之前强制继电器驱动引脚拉低，这样即使后续某步
     * （如时钟配置）挂死，PA3 也不会在上电时卡在高电平。*/
    App_RelayPinsInitLow();

    //时钟配置 
    App_ClkCfg();
    /* 切到 PLL（200MHz）后刷新 SystemCoreClock，使 bsp_ir / bsp_relay
     * 中基于 DWT 的计时使用真实 CPU 频率。*/
    SystemCoreClockUpdate();
    //端口配置
    App_PortCfg();
    /* 初始化 USART1（PA12 TX / PA11 RX）用于调试输出。必须在 LL_PERIPH_WP
     * 之前（FCG1 时钟门控写受写保护），且在 App_PortCfg 之后（PA11/PA12
     * 引脚复用必须已完成）。*/
    App_Uart1Init();
    /* 对部分所需外设加寄存器写保护。*/
    LL_PERIPH_WP(LL_PERIPH_ALL);

    /* 开机标志：PA6（蜂鸣器）脉冲证明本固件正在运行。
     * 若看不到这声脉冲，说明芯片没在跑这个构建（旧固件）。
     * 若看得到脉冲但 PA3 仍为高，则是 PA3 网络上的硬件强驱动。*/
    App_BootMarker();

    /* 外设初始化 */
    Relay_Init();
    IR_Init();

#if (RELAY_SELFTEST_ON_BOOT == 1U)
    /* 直接驱动继电器线圈（不经过 IR、不经过 DWT）以验证硬件。*/
    App_RelaySelfTest();
#endif

    /* USART1 开机横幅。在 PA12 上以 115200 8N1 打开串口监视器。
     * 看到这行说明 UART 通路正常；若什么都没有，多半是波特率（BRR）+
     * 或 PA12 引脚复用有误（见 App_Uart1Init 的 note）。列出期望码
     * 方便用户与遥控实际发送的码（主循环每解出一帧都打印）对比。*/
    App_Uart1PutStr("\r\nUART1 ready. expect A=0x00FF C=0x45BA(open)/0x46B9(close)\r\n");

    /* =========================================================================
     * 主循环 —— 红外继电器控制 + 诊断蜂鸣
     *
     * 按遥控时的判定表：
     *   - 按了没反应（寂静）
     *       -> EXINT8 中断没触发，或帧解码失败。
     *   - 3 声短哔（无继电器咔嗒）
     *       -> 帧解码成功，但 addr/cmd 跟期望的
     *          0x00FF / 0x45BA / 0x46B9 不符。遥控发送了不同的码。
     *   - 1 声长哔 + 继电器咔嗒
     *       -> 完全成功。
     * ========================================================================= */
    for (;;) {
        uint16_t u16Addr = 0U;
        uint16_t u16Cmd  = 0U;

        /* 把红外命令派发给继电器 */
        if (IR_GetFrame(&u16Addr, &u16Cmd)) {
            /* 间隔，使结果蜂鸣与 tick 明确分开。*/
            DDL_DelayMS(150U);

            if ((u16Addr == IR_NEC_ADDR) &&
                ((u16Cmd == IR_NEC_CMD_OPEN) || (u16Cmd == IR_NEC_CMD_CLOSE))) {
                /* 匹配：记录日志，一声长哔，然后驱动继电器。*/
                App_Uart1PutStr("match   A=");
                App_Uart1PutHex16(u16Addr);
                App_Uart1PutStr(" C=");
                App_Uart1PutHex16(u16Cmd);
                App_Uart1PutChar('\r');
                App_Uart1PutChar('\n');
                GPIO_SetPins(GPIO_PORT_A, GPIO_PIN_06);
                DDL_DelayMS(200U);
                GPIO_ResetPins(GPIO_PORT_A, GPIO_PIN_06);
                if (u16Cmd == IR_NEC_CMD_OPEN) {
                    Relay_Open();      /* 按键1：+open  */
                } else {
                    Relay_Close();     /* 按键2：+close */
                }
            } else {
                /* 有效的 NEC 帧，但 addr/cmd 跟期望的
                 * 0x00FF / 0x45BA / 0x46B9 不符。打印实际解码值，方便
                 * 用户据以更新 bsp_ir.h 里的 IR_NEC_ADDR / IR_NEC_CMD_*，
                 * 然后 3 声短哔作为"码不匹配"的听觉信号。*/
                App_Uart1PutStr("mismatch A=");
                App_Uart1PutHex16(u16Addr);
                App_Uart1PutStr(" C=");
                App_Uart1PutHex16(u16Cmd);
                App_Uart1PutChar('\r');
                App_Uart1PutChar('\n');
                for (uint8_t i = 0U; i < 3U; i++) {
                    GPIO_SetPins(GPIO_PORT_A, GPIO_PIN_06);
                    DDL_DelayMS(50U);
                    GPIO_ResetPins(GPIO_PORT_A, GPIO_PIN_06);
                    DDL_DelayMS(100U);
                }
            }
        }

        /* 非阻塞继电器脉冲管理 */
        Relay_Tick();
    }
}


/**
 * @}
 */

/**
 * @}
 */

/*******************************************************************************
 * 文件结束（未截断）
 ******************************************************************************/
