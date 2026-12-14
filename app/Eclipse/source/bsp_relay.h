/**
 *******************************************************************************
 * @file  bsp_relay.h
 * @brief Latching relay driver via two CN8023A H-bridge drivers.
 *        Hardware (board CDZ-HC460-V2, verified from netlist):
 *          U5 (CN8023A): INA=PA3, INB=PA4  -> relay U8 (HFE10-2/24)
 *          U6 (CN8023A): INA=PB6, INB=PB5  -> relay U9 (HFE10-2/24)
 *        The two relays switch together (L/N of the charging load).
 *          OPEN  (SET)   : PA3=1, PB6=1, PA4=0, PB5=0
 *          CLOSE (RESET) : PA4=1, PB5=1, PA3=0, PB6=0
 *          OFF           : all four = 0
 *        A short pulse (RELAY_PULSE_MS) sets/resets the latching relay,
 *        then the coils are released to save power.
 @verbatim
   Change Logs:
   Date             Author          Notes
   2026-07-31       CDT             First version
 @endverbatim
 *******************************************************************************
 */
#ifndef __BSP_RELAY_H__
#define __BSP_RELAY_H__

/* C binding of definitions if building with C++ compiler */
#ifdef __cplusplus
extern "C"
{
#endif

#include "main.h"

/*******************************************************************************
 * Global pre-processor symbols/macros ('#define')
 ******************************************************************************/
/* Pulse duration per actuation (milliseconds).
 * HFE10-2 needs >=50ms (action time <=15ms). 100ms gives margin. */
#ifndef RELAY_PULSE_MS
#define RELAY_PULSE_MS          (100U)
#endif

/*******************************************************************************
 * Global function prototypes (definition in C source)
 ******************************************************************************/
/**
 * @brief  Initialize the relay driver (all coils off).
 * @param  None
 * @retval None
 * @note   Must be called after the system clock is configured.
 */
void Relay_Init(void);

/**
 * @brief  Drive both relays to SET (OPEN): PA3=1, PB6=1, PA4=0, PB5=0.
 *         Held for RELAY_PULSE_MS, then released by Relay_Tick().
 * @param  None
 * @retval None
 */
void Relay_Open(void);

/**
 * @brief  Drive both relays to RESET (CLOSE): PA4=1, PB5=1, PA3=0, PB6=0.
 *         Held for RELAY_PULSE_MS, then released by Relay_Tick().
 * @param  None
 * @retval None
 */
void Relay_Close(void);

/**
 * @brief  Main-loop polling function that turns the coil off once the
 *         pulse has elapsed. Non-blocking.
 * @param  None
 * @retval None
 */
void Relay_Tick(void);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_RELAY_H__ */

/*******************************************************************************
 * EOF (not truncated)
 ******************************************************************************/
