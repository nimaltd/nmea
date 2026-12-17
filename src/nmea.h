/**
 * @file        nmea.h
 * @brief       NMEA 0183 receiver for GPS, compass and echo sounder, on a UART with DMA.
 *
 * @author      Nima Askari (NimaLTD)
 * @website     https://nimaltd.com
 * @email       nima.askari@gmail.com
 * @github      https://www.github.com/nimaltd
 * @linkedin    https://www.linkedin.com/in/nimaltd
 * @youtube     https://www.youtube.com/@nimaltd
 * @instagram   https://instagram.com/github.nimaltd
 *
 * @copyright   (c) 2026 Nima Askari (NimaLTD)
 *              SPDX-License-Identifier: Apache-2.0
 *              See LICENSE.md in the project root for the full license text.
 */

#ifndef NMEA_H
#define NMEA_H

/*
 * ****************************************************************************************************
 * Includes
 * ****************************************************************************************************
*/

#include <stdbool.h>
#include <stdint.h>

#include "main.h"
#include "nmea_version.h"

#ifdef __cplusplus
extern "C"
{
#endif

/*
 * ****************************************************************************************************
 * Macros
 * ****************************************************************************************************
*/

/* The longest sentence kept, from the $ to the checksum. NMEA allows 82 with
   the line end, and some receivers send a little more. */
#define NMEA_LINE_MAX               100U

/* The smallest receive buffer nmea_init() takes. */
#define NMEA_SIZE_MIN               16U

/* What nmea_read() returns, and the bits of valid: one for each value, or
   group of values a sentence brings together. */
#define NMEA_TIME                   0x0001U  /**< hour, minute, second, millisecond.     */
#define NMEA_DATE                   0x0002U  /**< day, month, year.                      */
#define NMEA_POSITION               0x0004U  /**< latitude, longitude.                   */
#define NMEA_ALTITUDE               0x0008U  /**< altitude.                              */
#define NMEA_FIX                    0x0010U  /**< fix, satellites, hdop.                 */
#define NMEA_SPEED                  0x0020U  /**< speed.                                 */
#define NMEA_COURSE                 0x0040U  /**< course.                                */
#define NMEA_HEADING_TRUE           0x0080U  /**< heading_true.                          */
#define NMEA_HEADING_MAGNETIC       0x0100U  /**< heading_magnetic.                      */
#define NMEA_DEPTH                  0x0200U  /**< depth, depth_offset.                   */
#define NMEA_WATER_TEMPERATURE      0x0400U  /**< water_temperature.                     */

/*
 * ****************************************************************************************************
 * Types
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief Error values returned by nmea_init().
 */
typedef enum
{
    NMEA_ERR_NONE    = 0, /**< Receiving.                                                  */
    NMEA_ERR_INVALID = 1, /**< A buffer under NMEA_SIZE_MIN, or a UART with no DMA linked. */
    NMEA_ERR_HAL     = 2, /**< The HAL refused to start the reception.                     */

} nmea_err_t;

/*****************************************************************************************************/
/**
 * @brief The values, as nmea_read() hands them out.
 */
typedef struct
{
    uint32_t valid;             /**< NMEA_ bits of the values that hold one.          */
    uint8_t  hour;              /**< UTC, 0 to 23.                                    */
    uint8_t  minute;            /**< 0 to 59.                                         */
    uint8_t  second;            /**< 0 to 60, with a leap second.                     */
    uint16_t millisecond;       /**< 0 to 999.                                        */
    uint8_t  day;               /**< 1 to 31.                                         */
    uint8_t  month;             /**< 1 to 12.                                         */
    uint16_t year;              /**< 1980 to 2079.                                    */
    int32_t  latitude;          /**< 1e-7 degrees, north positive: 481173000.         */
    int32_t  longitude;         /**< 1e-7 degrees, east positive.                     */
    int32_t  altitude;          /**< mm above mean sea level.                         */
    uint8_t  fix;               /**< 0 none, 1 GPS, 2 DGPS, 4 RTK, 5 RTK float.       */
    uint8_t  satellites;        /**< Satellites used.                                 */
    uint16_t hdop;              /**< Horizontal dilution of precision, hundredths.    */
    uint32_t speed;             /**< Over ground, mm/s.                               */
    uint16_t course;            /**< Over ground, hundredths of a degree from north.  */
    uint16_t heading_true;      /**< Hundredths of a degree from true north.          */
    uint16_t heading_magnetic;  /**< Hundredths of a degree from magnetic north.      */
    uint32_t depth;             /**< mm below the transducer.                         */
    int32_t  depth_offset;      /**< mm from the transducer: + to the waterline,
                                     - to the keel.                                   */
    int16_t  water_temperature; /**< Hundredths of a degree Celsius.                  */

} nmea_data_t;

/*****************************************************************************************************/
/**
 * @brief One receiver. Declare one per UART and hand it to nmea_init().
 */
typedef struct
{
    UART_HandleTypeDef *huart;             /**< The UART, NULL until nmea_init() works.          */
    uint8_t            *memory;            /**< The buffer the DMA writes round and round.       */
    uint16_t           size;               /**< Its size in bytes.                               */
    __IO uint16_t      head;               /**< Where the DMA has written to, from nmea_irq().   */
    uint16_t           tail;               /**< The next byte nmea_read() reads.                 */
    uint16_t           start;              /**< Where the reception under way began.             */
    uint8_t            length;             /**< Characters in line, 0 between sentences.         */
    char               line[NMEA_LINE_MAX]; /**< The sentence coming in.                         */
    uint32_t           fresh;              /**< NMEA_ bits of the sentences being read.          */
    uint32_t           sentences;          /**< Sentences with a good checksum, of any kind.     */
    uint32_t           errors;             /**< Sentences, and values in them, dropped.          */
    nmea_data_t        data;               /**< The values, as the sentences left them.          */

} nmea_t;

/*
 * ****************************************************************************************************
 * Public function prototypes
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief Start receiving on a UART, by DMA into memory, round and round.
 */
nmea_err_t nmea_init(nmea_t *handle, UART_HandleTypeDef *huart, uint8_t *memory, uint16_t size);

/*****************************************************************************************************/
/**
 * @brief Read the sentences that have come in, and copy the values out. Not from an interrupt.
 */
uint32_t nmea_read(nmea_t *handle, nmea_data_t *data);

/*****************************************************************************************************/
/**
 * @brief Hand on the UART's receive event. Call it from HAL_UARTEx_RxEventCallback().
 */
void nmea_irq(nmea_t *handle, uint16_t size);

#ifdef __cplusplus
}
#endif

#endif /* NMEA_H */
