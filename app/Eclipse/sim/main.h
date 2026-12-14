/**
 *******************************************************************************
 * @file  sim/main.h
 * @brief HOST-ONLY mock of the HC32F460 HAL surface used by bsp_ir.c /
 *        bsp_relay.c. This file SHADOWS source/main.h when the simulator is
 *        built with -Isim. It is NOT part of the embedded build.
 *******************************************************************************
 */
#ifndef __SIM_MAIN_H__
#define __SIM_MAIN_H__

#include <stdint.h>
#include <stdbool.h>

/*******************************************************************************
 * Mock types (mirroring the HC32 LL driver surface)
 ******************************************************************************/
typedef enum {
    PIN_RESET = 0U,
    PIN_SET   = 1U,
} en_pin_state_t;

typedef enum {
    DISABLE = 0U,
    ENABLE  = 1U,
} en_functional_state_t;

typedef void (*func_ptr_t)(void);

/* interrupt source / irqn are plain integers in the mock */
typedef int32_t en_int_src_t;
typedef int32_t IRQn_Type;

typedef struct {
    uint32_t u32Filter;
    uint32_t u32FilterClock;
    uint32_t u32Edge;
} stc_extint_init_t;

typedef struct {
    en_int_src_t enIntSrc;
    IRQn_Type    enIRQn;
    func_ptr_t   pfnCallback;
} stc_irq_signin_config_t;

/*******************************************************************************
 * Mock DWT / CoreDebug registers
 ******************************************************************************/
typedef struct {
    volatile uint32_t CTRL;     /* offset 0x000 */
    volatile uint32_t CYCCNT;   /* offset 0x004 */
} DWT_Type;

typedef struct {
    volatile uint32_t DEMCR;
} CoreDebug_Type;

extern DWT_Type      *DWT;
extern CoreDebug_Type *CoreDebug;

/*******************************************************************************
 * Mock macros (values match the real HC32 headers where it matters)
 ******************************************************************************/
#define GPIO_PORT_A                 (0x00U)
#define GPIO_PORT_B                 (0x01U)
#define GPIO_PIN_03                 (0x0008U)
#define GPIO_PIN_04                 (0x0010U)
#define GPIO_PIN_05                 (0x0020U)
#define GPIO_PIN_06                 (0x0040U)
#define GPIO_PIN_08                 (0x0100U)
#define GPIO_PIN_09                 (0x0200U)

#define EXTINT_CH08                 (1UL << 8U)
#define EXTINT_FILTER_OFF           (0UL)
#define EXTINT_FCLK_DIV1            (0UL)
#define EXTINT_TRIG_FALLING         (0UL)
#define EXTINT_TRIG_RISING          (1UL)
#define EXTINT_TRIG_BOTH            (2UL)

#define INT_SRC_PORT_EIRQ8          ((en_int_src_t)8)
#define INT008_IRQn                 ((IRQn_Type)8)
#define DDL_IRQ_PRIO_05             (5U)

#define CoreDebug_DEMCR_TRCENA_Msk  (1UL << 24U)
#define DWT_CTRL_CYCCNTENA_Msk      (1UL << 0U)

/*******************************************************************************
 * Mock function prototypes
 ******************************************************************************/
extern uint32_t SystemCoreClock;
void SystemCoreClockUpdate(void);

en_pin_state_t GPIO_ReadInputPins(uint8_t u8Port, uint16_t u16Pin);
void GPIO_SetPins(uint8_t u8Port, uint16_t u16Pin);
void GPIO_ResetPins(uint8_t u8Port, uint16_t u16Pin);

int32_t EXTINT_Init(uint32_t u32Ch, const stc_extint_init_t *pstcExtIntInit);
int32_t EXTINT_StructInit(stc_extint_init_t *pstcExtIntInit);
void EXTINT_ClearExtIntStatus(uint32_t u32ExtIntCh);

int32_t INTC_IrqSignIn(const stc_irq_signin_config_t *pstcIrqSignConfig);

void NVIC_ClearPendingIRQ(IRQn_Type enIRQn);
void NVIC_SetPriority(IRQn_Type enIRQn, uint32_t u32Priority);
void NVIC_EnableIRQ(IRQn_Type enIRQn);

/* CMSIS intrinsics (mocked) */
uint32_t __get_PRIMASK(void);
void     __set_PRIMASK(uint32_t u32PriMask);
void     __disable_irq(void);
void     __enable_irq(void);

#endif /* __SIM_MAIN_H__ */
