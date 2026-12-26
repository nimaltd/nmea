/**
 * @file        nmea.h
 * @brief       NMEA 0183 receiver for GPS, compass, sounder, wind and weather, on a UART with DMA.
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
#include "nmea_config.h"
#include "nmea_version.h"

/*
 * ****************************************************************************************************
 * Configuration checks
 * ****************************************************************************************************
*/

/* Checked here and never in nmea_config.h. The part of that file between its
   USER CODE markers is the user's and survives every update, so a check in it
   could be edited away, and one added later would never reach it. */
#if !defined(NMEA_USE_GNSS) || !defined(NMEA_USE_ACCURACY) || !defined(NMEA_USE_SATELLITES) ||        \
    !defined(NMEA_USE_HEADING) || !defined(NMEA_USE_WATER) || !defined(NMEA_USE_WIND) ||              \
    !defined(NMEA_USE_WEATHER) || !defined(NMEA_USE_ROUTE)
#error "One of the eight NMEA_USE_ settings is not defined. Add it to nmea_config.h"
#elif (NMEA_USE_GNSS + NMEA_USE_ACCURACY + NMEA_USE_SATELLITES + NMEA_USE_HEADING + NMEA_USE_WATER +  \
       NMEA_USE_WIND + NMEA_USE_WEATHER + NMEA_USE_ROUTE) == 0
#error "Every NMEA_USE_ in nmea_config.h is 0. Set what your project needs to 1"
#endif

#if NMEA_USE_SATELLITES
#ifndef NMEA_SATELLITES_MAX
#error "NMEA_SATELLITES_MAX is not defined. Add it to nmea_config.h"
#elif (NMEA_SATELLITES_MAX < 1) || (NMEA_SATELLITES_MAX > 255)
#error "NMEA_SATELLITES_MAX must be 1 to 255"
#endif
#endif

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
#if NMEA_USE_GNSS
#define NMEA_TIME                   0x00000001U /**< hour, minute, second, millisecond.        */
#define NMEA_DATE                   0x00000002U /**< day, month, year.                         */
#define NMEA_POSITION               0x00000004U /**< latitude, longitude.                      */
#define NMEA_ALTITUDE               0x00000008U /**< altitude.                                 */
#define NMEA_FIX                    0x00000010U /**< fix, satellites, hdop.                    */
#define NMEA_SPEED                  0x00000020U /**< speed.                                    */
#define NMEA_COURSE                 0x00000040U /**< course.                                   */
#endif

#if NMEA_USE_ACCURACY
#define NMEA_DOP                    0x00001000U /**< fix_type, pdop, vdop.                     */
#define NMEA_ACCURACY               0x00002000U /**< latitude_, longitude_, altitude_error.    */
#endif

#if NMEA_USE_SATELLITES
#define NMEA_SATELLITES             0x00004000U /**< view and in_view, in nmea_t.              */
#endif

#if NMEA_USE_HEADING
#define NMEA_HEADING_TRUE           0x00000080U /**< heading_true.                             */
#define NMEA_HEADING_MAGNETIC       0x00000100U /**< heading_magnetic.                         */
#define NMEA_VARIATION              0x00000800U /**< variation.                                */
#define NMEA_TURN                   0x00008000U /**< turn.                                     */
#define NMEA_RUDDER                 0x00010000U /**< rudder.                                   */
#endif

#if NMEA_USE_WATER
#define NMEA_DEPTH                  0x00000200U /**< depth, depth_offset.                      */
#define NMEA_WATER_TEMPERATURE      0x00000400U /**< water_temperature.                        */
#define NMEA_WATER_SPEED            0x00020000U /**< water_speed.                              */
#define NMEA_WATER_DISTANCE         0x00040000U /**< water_distance.                           */
#define NMEA_WATER_TRIP             0x10000000U /**< water_trip.                               */
#endif

#if NMEA_USE_WIND
#define NMEA_WIND_APPARENT          0x00080000U /**< wind_apparent.                            */
#define NMEA_WIND_TRUE              0x00100000U /**< wind_true.                                */
#define NMEA_WIND_GROUND            0x00200000U /**< wind_ground.                              */
#endif

#if NMEA_USE_WEATHER
#define NMEA_PRESSURE               0x00400000U /**< pressure.                                 */
#define NMEA_AIR_TEMPERATURE        0x00800000U /**< air_temperature.                          */
#define NMEA_HUMIDITY               0x01000000U /**< humidity.                                 */
#define NMEA_DEW_POINT              0x02000000U /**< dew_point.                                */
#endif

#if NMEA_USE_ROUTE
#define NMEA_CROSS_TRACK            0x04000000U /**< cross_track.                              */
#define NMEA_WAYPOINT               0x08000000U /**< Every waypoint_ member.                   */
#endif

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

#if NMEA_USE_SATELLITES

/*****************************************************************************************************/
/**
 * @brief A satellite in view.
 */
typedef struct
{
    uint16_t id;        /**< Its number, as the receiver gives it.                              */
    uint16_t azimuth;   /**< Degrees from true north, 0 to 359. 0 if not known yet.             */
    int8_t   elevation; /**< Degrees above the horizon, -90 to 90. 0 if not known yet.          */
    uint8_t  snr;       /**< Signal to noise in dB, 0 to 99. 0 is not tracked.                  */
    char     system;    /**< P GPS, L GLONASS, A Galileo, B BeiDou, Q QZSS, I NavIC, N mixed.   */
    uint8_t  signal;    /**< The band, as NMEA 4.11 numbers them. 0 from an older receiver.     */
    bool     seen;      /**< nmea's own: in the sentences coming in.                            */

} nmea_satellite_t;

#endif

#if NMEA_USE_WIND

/*****************************************************************************************************/
/**
 * @brief A wind: how fast, and from where.
 */
typedef struct
{
    uint32_t speed; /**< mm/s.                      */
    uint16_t angle; /**< Hundredths of a degree.    */

} nmea_wind_t;

#endif

/*****************************************************************************************************/
/**
 * @brief The values, as nmea_read() hands them out.
 */
typedef struct
{
    uint32_t    valid;              /**< NMEA_ bits of the values that hold one.          */
    uint32_t    sentences;          /**< Sentences with a good checksum, of any kind.     */
    uint32_t    errors;             /**< Sentences, and values in them, dropped.          */

#if NMEA_USE_GNSS
    uint8_t     hour;               /**< UTC, 0 to 23.                                    */
    uint8_t     minute;             /**< 0 to 59.                                         */
    uint8_t     second;             /**< 0 to 60, with a leap second.                     */
    uint16_t    millisecond;        /**< 0 to 999.                                        */
    uint8_t     day;                /**< 1 to 31.                                         */
    uint8_t     month;              /**< 1 to 12.                                         */
    uint16_t    year;               /**< 1980 to 2079.                                    */
    int32_t     latitude;           /**< 1e-7 degrees, north positive: 481173000.         */
    int32_t     longitude;          /**< 1e-7 degrees, east positive.                     */
    int32_t     altitude;           /**< mm above mean sea level.                         */
    uint8_t     fix;                /**< 0 none, 1 GPS, 2 DGPS, 3 PPS, 4 RTK, 5 RTK float,
                                         6 estimated, 7 manual, 8 simulated.             */
    uint8_t     satellites;         /**< Satellites used.                                 */
    uint16_t    hdop;               /**< Horizontal dilution of precision, hundredths.    */
    uint32_t    speed;              /**< Over ground, mm/s.                               */
    uint16_t    course;             /**< Over ground, hundredths of a degree from north.  */
#endif

#if NMEA_USE_ACCURACY
    uint8_t     fix_type;           /**< 1 none, 2 is 2D, 3 is 3D.                        */
    uint16_t    pdop;               /**< Dilution of precision in space, hundredths.      */
    uint16_t    vdop;               /**< And in height.                                   */
    uint32_t    latitude_error;     /**< One standard deviation, mm.                      */
    uint32_t    longitude_error;    /**< One standard deviation, mm.                      */
    uint32_t    altitude_error;     /**< One standard deviation, mm.                      */
#endif

#if NMEA_USE_HEADING
    uint16_t    heading_true;       /**< Hundredths of a degree from true north.          */
    uint16_t    heading_magnetic;   /**< Hundredths of a degree from magnetic north.      */
    int16_t     variation;          /**< True less magnetic, hundredths of a degree, east
                                         positive.                                       */
    int16_t     rudder;             /**< Hundredths of a degree, + turns to starboard.    */
    int32_t     turn;               /**< Hundredths of a degree a minute, + to starboard. */
#endif

#if NMEA_USE_WATER
    uint32_t    depth;              /**< mm below the transducer.                         */
    int32_t     depth_offset;       /**< mm from the transducer: + to the waterline,
                                         - to the keel.                                  */
    uint32_t    water_speed;        /**< Through the water, mm/s.                         */
    uint32_t    water_distance;     /**< Through the water over all, m.                   */
    uint32_t    water_trip;         /**< Through the water since the log's reset, m.      */
    int16_t     water_temperature;  /**< Hundredths of a degree Celsius.                  */
#endif

#if NMEA_USE_WIND
    nmea_wind_t wind_apparent;      /**< As felt on board, from the bow clockwise.        */
    nmea_wind_t wind_true;          /**< Less the boat's own speed, from the bow.         */
    nmea_wind_t wind_ground;        /**< From true north: where it blows from.            */
#endif

#if NMEA_USE_WEATHER
    uint32_t    pressure;           /**< Pa: 101325.                                      */
    int16_t     air_temperature;    /**< Hundredths of a degree Celsius.                  */
    int16_t     dew_point;          /**< Hundredths of a degree Celsius.                  */
    uint16_t    humidity;           /**< Relative, hundredths of a percent.               */
#endif

#if NMEA_USE_ROUTE
    int32_t     cross_track;        /**< m off the route: + steer right, - steer left.    */
    int32_t     waypoint_latitude;  /**< 1e-7 degrees, north positive.                    */
    int32_t     waypoint_longitude; /**< 1e-7 degrees, east positive.                     */
    uint32_t    waypoint_distance;  /**< m.                                               */
    int32_t     waypoint_speed;     /**< Towards it, mm/s. Negative is going away.        */
    uint16_t    waypoint_bearing;   /**< Hundredths of a degree from true north.          */
    bool        waypoint_arrived;   /**< Inside its arrival circle.                       */
#endif

} nmea_data_t;

#if NMEA_USE_SATELLITES

/*****************************************************************************************************/
/**
 * @brief The satellites in view.
 */
typedef struct
{
    uint8_t          in_view;                   /**< Satellites in view.     */
    nmea_satellite_t view[NMEA_SATELLITES_MAX]; /**< The satellites in view. */

} nmea_sky_t;

#endif

/*****************************************************************************************************/
/**
 * @brief What the library keeps for itself. Not yours to read or to change.
 */
typedef struct
{
    UART_HandleTypeDef *huart;              /**< The UART, NULL until nmea_init() works.        */
    uint8_t            *memory;             /**< The buffer the DMA writes round and round.     */
    uint16_t           size;                /**< Its size in bytes.                             */
    __IO uint16_t      head;                /**< Where the DMA has written to, from nmea_irq(). */
    uint16_t           tail;                /**< The next byte nmea_read() reads.               */
    uint16_t           start;               /**< Where the reception under way began.           */
    uint8_t            length;              /**< Characters in line, 0 between sentences.       */
    char               line[NMEA_LINE_MAX]; /**< The sentence coming in.                        */
    uint32_t           fresh;               /**< NMEA_ bits of the sentences being read.        */

#if NMEA_USE_SATELLITES
    uint8_t            fields;              /**< Fields in the sentence being read.             */
    uint8_t            next;                /**< The GSV to come next, 0 until a first one.     */
#endif

} nmea_priv_t;

/*****************************************************************************************************/
/**
 * @brief One receiver. Declare one per UART and hand it to nmea_init().
 */
typedef struct
{
    nmea_data_t data; /**< The values, as the sentences left them. */

#if NMEA_USE_SATELLITES
    nmea_sky_t  sky;  /**< The satellites in view.                 */
#endif

    nmea_priv_t priv; /**< The library's own.                      */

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
