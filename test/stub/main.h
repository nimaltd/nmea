/**
 * @file        main.h
 * @brief       Host stub standing in for the CubeMX generated main.h and the HAL.
 *
 * @author      Nima Askari (NimaLTD)
 * @website     https://nimaltd.com
 * @email       nima.askari@gmail.com
 * @github      https://www.github.com/nimaltd
 *
 * @copyright   (c) 2026 Nima Askari (NimaLTD)
 *              SPDX-License-Identifier: Apache-2.0
 *              See LICENSE.md in the project root for the full license text.
 *
 * @note        This file exists only so the library can be compiled and tested
 *              on a PC. It is not part of the shipped library, and it is never
 *              on the include path of a real STM32 build.
 */

#ifndef MAIN_H
#define MAIN_H

/*
 * ****************************************************************************************************
 * Includes
 * ****************************************************************************************************
*/

#include <stdint.h>

/*
 * ****************************************************************************************************
 * Macros
 * ****************************************************************************************************
*/

#define __IO                        volatile

/* As the HAL defines it with USE_FULL_ASSERT set, so the tests see a NULL
   argument stopped. The tests define assert_failed(). */
#define assert_param(expr)          ((expr) ? (void)0U : assert_failed((uint8_t *)__FILE__, __LINE__))

/* The values the HAL has, from the STM32F4 one. */
#define HAL_UART_STATE_READY        0x00000020U
#define HAL_UART_STATE_BUSY_RX      0x00000022U

/*
 * ****************************************************************************************************
 * Types
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief What HAL functions return.
 */
typedef enum
{
    HAL_OK      = 0, /**< Done.    */
    HAL_ERROR   = 1, /**< Refused. */
    HAL_BUSY    = 2, /**< Busy.    */
    HAL_TIMEOUT = 3, /**< Late.    */

} HAL_StatusTypeDef;

/*****************************************************************************************************/
/**
 * @brief A DMA channel. The tests only need it to be there.
 */
typedef struct
{
    uint32_t Mode; /**< C wants a member. */

} DMA_HandleTypeDef;

/*****************************************************************************************************/
/**
 * @brief A UART, as CubeMX sets it up, with what the library reads of it.
 */
typedef struct
{
    DMA_HandleTypeDef *hdmarx;  /**< The DMA on its receive, NULL without one.   */
    __IO uint32_t     RxState;  /**< HAL_UART_STATE_BUSY_RX while it receives.   */

} UART_HandleTypeDef;

/*
 * ****************************************************************************************************
 * Public function prototypes
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief Where a failed assert_param lands. The tests define it.
 */
void assert_failed(uint8_t *file, uint32_t line);

/*****************************************************************************************************/
/**
 * @brief Receive by DMA, with an event half way, at the end, and when the line goes idle.
 */
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *huart, uint8_t *pData,
                                               uint16_t Size);

/*****************************************************************************************************/
/**
 * @brief Stop a reception, and wait until it has.
 */
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *huart);

#endif /* MAIN_H */
