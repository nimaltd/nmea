/**
 * @file        test_groups.c
 * @brief       Host unit tests for nmea's sentences, group by group of nmea_config.h.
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
 * @note        Built with every group, with each one alone, and with the
 *              shipped nmea_config.h. test_nmea.c has the UART, the DMA and the
 *              reading of numbers. Here a sentence is put straight into memory.
 */

/*
 * ****************************************************************************************************
 * Includes
 * ****************************************************************************************************
*/

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "nmea.h"
#include "unity.h"

/*
 * ****************************************************************************************************
 * Macros
 * ****************************************************************************************************
*/

/* The bits of a group, or none when it is off. The names of a group that is off
   do not exist, and are dropped here before the compiler sees them. */
#if NMEA_USE_GNSS
#define GNSS(bits)          (bits)
#else
#define GNSS(bits)          0U
#endif
#if NMEA_USE_ACCURACY
#define ACCURACY(bits)      (bits)
#else
#define ACCURACY(bits)      0U
#endif
#if NMEA_USE_SATELLITES
#define SATELLITES(bits)    (bits)
#else
#define SATELLITES(bits)    0U
#endif
#if NMEA_USE_HEADING
#define HEADING(bits)       (bits)
#else
#define HEADING(bits)       0U
#endif
#if NMEA_USE_WATER
#define WATER(bits)         (bits)
#else
#define WATER(bits)         0U
#endif
#if NMEA_USE_WIND
#define WIND(bits)          (bits)
#else
#define WIND(bits)          0U
#endif
#if NMEA_USE_WEATHER
#define WEATHER(bits)       (bits)
#else
#define WEATHER(bits)       0U
#endif
#if NMEA_USE_ROUTE
#define ROUTE(bits)         (bits)
#else
#define ROUTE(bits)         0U
#endif

/*
 * ****************************************************************************************************
 * Variables
 * ****************************************************************************************************
*/

static nmea_t             gps;
static nmea_data_t        data;
static uint8_t            memory[256];
static uint16_t           at;
static DMA_HandleTypeDef  hdma;
static UART_HandleTypeDef huart;

/*
 * ****************************************************************************************************
 * Helpers
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief Put one sentence in memory, with its checksum, and read it.
 */
static uint32_t take(const char *body)
{
    char        text[200];
    uint8_t     sum = 0U;
    const char *c;

    for (c = body; *c != '\0'; c++)
    {
        sum ^= (uint8_t)*c;
    }

    (void)snprintf(text, sizeof(text), "$%s*%02X\r\n", body, sum);

    for (c = text; *c != '\0'; c++)
    {
        memory[at] = (uint8_t)*c;
        at         = (uint16_t)((at + 1U) % sizeof(memory));
    }

    nmea_irq(&gps, at);

    return nmea_read(&gps, &data);
}

/*
 * ****************************************************************************************************
 * The HAL and the asserts, as the library sees them
 * ****************************************************************************************************
*/

void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;
    TEST_FAIL_MESSAGE("assert_param failed");
}

HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *uart, uint8_t *pData,
                                               uint16_t Size)
{
    (void)pData;
    (void)Size;
    uart->RxState = HAL_UART_STATE_BUSY_RX;

    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *uart)
{
    uart->RxState = HAL_UART_STATE_READY;

    return HAL_OK;
}

/*
 * ****************************************************************************************************
 * Set up and tear down
 * ****************************************************************************************************
*/

void setUp(void)
{
    huart.hdmarx  = &hdma;
    huart.RxState = HAL_UART_STATE_READY;
    at            = 0U;

    memset(&data, 0, sizeof(data));
    TEST_ASSERT_EQUAL(NMEA_ERR_NONE, nmea_init(&gps, &huart, memory, sizeof(memory)));
}

void tearDown(void)
{
}

/*
 * ****************************************************************************************************
 * Tests
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief Every sentence nmea reads: its own bits with its group on, and passed by with it off.
 */
static void test_every_sentence(void)
{
    static const struct
    {
        const char *body;
        uint32_t    bits;

    } sentences[] = {
        { "GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,",
          GNSS(NMEA_TIME | NMEA_FIX | NMEA_POSITION | NMEA_ALTITUDE) },
        { "GNGNS,122310.2,3722.425671,N,12258.856215,W,DA,14,0.9,1005.543,6.5,,",
          GNSS(NMEA_TIME | NMEA_FIX | NMEA_POSITION | NMEA_ALTITUDE) },
        { "GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W",
          GNSS(NMEA_TIME | NMEA_DATE | NMEA_POSITION | NMEA_SPEED | NMEA_COURSE) },
        { "GPGLL,4916.45,N,12311.12,W,225444,A", GNSS(NMEA_TIME | NMEA_POSITION) },
        { "GPVTG,054.7,T,034.4,M,005.5,N,010.2,K", GNSS(NMEA_SPEED | NMEA_COURSE) },
        { "GPZDA,201530.00,04,07,2002,00,00", GNSS(NMEA_TIME | NMEA_DATE) },
        { "GPGSA,A,3,04,05,,09,12,,,24,,,,,2.5,1.3,2.1", ACCURACY(NMEA_DOP) },
        { "GPGST,024603.00,3.2,6.6,4.7,47.3,5.8,5.6,22.0", ACCURACY(NMEA_ACCURACY) },
        { "GPGSV,1,1,01,01,40,083,46", SATELLITES(NMEA_SATELLITES) },
        { "HEHDT,274.07,T", HEADING(NMEA_HEADING_TRUE) },
        { "HETHS,274.07,A", HEADING(NMEA_HEADING_TRUE) },
        { "HCHDM,271.1,M", HEADING(NMEA_HEADING_MAGNETIC) },
        { "HCHDG,101.1,,,7.1,W", HEADING(NMEA_HEADING_MAGNETIC | NMEA_VARIATION) },
        { "HEROT,-35.6,A", HEADING(NMEA_TURN) },
        { "AGRSA,-5.5,A,,V", HEADING(NMEA_RUDDER) },
        { "SDDPT,4.5,0.3", WATER(NMEA_DEPTH) },
        { "SDDBT,7.7,f,2.3,M,1.3,F", WATER(NMEA_DEPTH) },
        { "YXMTW,17.5,C", WATER(NMEA_WATER_TEMPERATURE) },
        { "VWVHW,,T,,M,5.5,N,10.2,K", WATER(NMEA_WATER_SPEED) },
        { "VWVLW,2.8,N,0.5,N", WATER(NMEA_WATER_DISTANCE | NMEA_WATER_TRIP) },
        { "WIMWV,214.8,R,0.1,K,A", WIND(NMEA_WIND_APPARENT) },
        { "WIMWV,214.8,T,0.1,K,A", WIND(NMEA_WIND_TRUE) },
        { "WIMWD,270.0,T,268.0,M,12.4,N,6.4,M", WIND(NMEA_WIND_GROUND) },
        { "WIMDA,29.92,I,1.01325,B,21.5,C,,,45.2,,9.1,C,,,,,,,,",
          WEATHER(NMEA_PRESSURE | NMEA_AIR_TEMPERATURE | NMEA_HUMIDITY | NMEA_DEW_POINT) },
        { "GPRMB,A,0.66,L,003,004,4917.24,N,12309.57,W,001.3,052.5,000.5,V",
          ROUTE(NMEA_CROSS_TRACK | NMEA_WAYPOINT) },

        /* Garmin's own, and no RMB, whatever its letters say. */
        { "PGRMB,0.0,200,,,,K,,N,W", 0U },
        { "YXXDR,C,21.5,C,AIRTEMP", 0U },
    };

    uint32_t valid = 0U;
    uint32_t i;

    for (i = 0U; i < (sizeof(sentences) / sizeof(sentences[0])); i++)
    {
        valid |= sentences[i].bits;
        TEST_ASSERT_EQUAL_HEX32_MESSAGE(sentences[i].bits, take(sentences[i].body),
                                        sentences[i].body);
        TEST_ASSERT_EQUAL_HEX32_MESSAGE(valid, data.valid, sentences[i].body);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0U, gps.data.errors, sentences[i].body);
        TEST_ASSERT_EQUAL_UINT32(i + 1U, gps.data.sentences);
    }

    TEST_ASSERT_NOT_EQUAL(0U, valid);
}

#if NMEA_USE_GNSS

/*****************************************************************************************************/
/**
 * @brief GNS, whose fix is a letter for each system.
 */
static void test_gns(void)
{
    static const struct
    {
        const char *letters;
        uint8_t     fix;

    } modes[] = {
        { "S", 8U }, { "M", 7U }, { "E", 6U }, { "A", 1U },  { "D", 2U },  { "P", 3U },  { "F", 5U },
        { "R", 4U }, { "NA", 1U }, { "AN", 1U }, { "FR", 4U }, { "RF", 4U }, { "ES", 6U },
        { "DAAANN", 2U },
    };

    const uint32_t bits = NMEA_TIME | NMEA_FIX | NMEA_POSITION | NMEA_ALTITUDE;
    char           body[100];
    uint32_t       i;

    TEST_ASSERT_EQUAL_HEX32(bits, take("GNGNS,122310.2,3722.425671,N,12258.856215,W,DA,14,0.9,1005.543,6.5,,"));
    TEST_ASSERT_EQUAL_UINT8(12U, data.hour);
    TEST_ASSERT_EQUAL_UINT16(200U, data.millisecond);
    TEST_ASSERT_EQUAL_INT32(373737612, data.latitude);
    TEST_ASSERT_EQUAL_INT32(-1229809370, data.longitude);
    TEST_ASSERT_EQUAL_UINT8(2U, data.fix);
    TEST_ASSERT_EQUAL_UINT8(14U, data.satellites);
    TEST_ASSERT_EQUAL_UINT16(90U, data.hdop);
    TEST_ASSERT_EQUAL_INT32(1005543, data.altitude);

    for (i = 0U; i < (sizeof(modes) / sizeof(modes[0])); i++)
    {
        (void)snprintf(body, sizeof(body), "GNGNS,122310,0100.0,N,00200.0,E,%s,14,0.9,1.0,6.5,,",
                       modes[i].letters);
        TEST_ASSERT_EQUAL_HEX32_MESSAGE(bits, take(body), modes[i].letters);
        TEST_ASSERT_EQUAL_HEX32_MESSAGE(bits, data.valid, modes[i].letters);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(modes[i].fix, data.fix, modes[i].letters);
    }

    /* A letter nobody knows, or none: the fix is dropped, the rest is read. */
    TEST_ASSERT_EQUAL_HEX32(bits & ~NMEA_FIX,
                            take("GNGNS,122310,0300.0,N,00200.0,E,RX,14,0.9,1.0,6.5,,"));
    TEST_ASSERT_EQUAL_HEX32(bits & ~NMEA_FIX,
                            take("GNGNS,122310,0300.0,N,00200.0,E,,14,0.9,1.0,6.5,,"));
    TEST_ASSERT_EQUAL_UINT32(2U, gps.data.errors);
    TEST_ASSERT_EQUAL_UINT8(2U, data.fix);
    TEST_ASSERT_EQUAL_INT32(30000000, data.latitude);

    /* No system with a fix. */
    TEST_ASSERT_EQUAL_HEX32(bits, take("GNGNS,122311,0300.0,N,00200.0,E,NN,00,99.99,1.0,6.5,,"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_TIME | NMEA_FIX, data.valid);
    TEST_ASSERT_EQUAL_UINT8(0U, data.fix);
}

/*****************************************************************************************************/
/**
 * @brief GLL and VTG.
 */
static void test_gll_and_vtg(void)
{
    TEST_ASSERT_EQUAL_HEX32(NMEA_TIME | NMEA_POSITION,
                            take("GPGLL,4916.45,N,12311.12,W,225444,A,A"));
    TEST_ASSERT_EQUAL_INT32(492741667, data.latitude);
    TEST_ASSERT_EQUAL_INT32(-1231853333, data.longitude);
    TEST_ASSERT_EQUAL_UINT8(22U, data.hour);
    TEST_ASSERT_EQUAL_UINT8(44U, data.second);

    /* Void. */
    TEST_ASSERT_EQUAL_HEX32(NMEA_TIME | NMEA_POSITION,
                            take("GPGLL,0100.00,N,00100.00,E,225445,V,N"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_TIME, data.valid);
    TEST_ASSERT_EQUAL_INT32(492741667, data.latitude);

    /* 5.5 knots is 2829.4 mm/s. */
    TEST_ASSERT_EQUAL_HEX32(NMEA_SPEED | NMEA_COURSE,
                            take("GPVTG,054.7,T,034.4,M,005.5,N,010.2,K,A"));
    TEST_ASSERT_EQUAL_UINT32(2829U, data.speed);
    TEST_ASSERT_EQUAL_UINT16(5470U, data.course);

    /* Standing still, there is no course. */
    TEST_ASSERT_EQUAL_HEX32(NMEA_SPEED | NMEA_COURSE, take("GPVTG,,T,,M,0.0,N,0.0,K,D"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_TIME | NMEA_SPEED, data.valid);
    TEST_ASSERT_EQUAL_UINT32(0U, data.speed);

    /* No fix, whatever it still sends. */
    TEST_ASSERT_EQUAL_HEX32(NMEA_SPEED | NMEA_COURSE,
                            take("GPVTG,054.7,T,034.4,M,005.5,N,010.2,K,N"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_TIME, data.valid);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);
}

/*****************************************************************************************************/
/**
 * @brief ZDA, the date of which comes whole or not at all.
 */
static void test_zda(void)
{
    static const char *const bad[] = {
        "GPZDA,201531,00,07,2002,,", "GPZDA,201531,32,07,2002,,", "GPZDA,201531,04,00,2002,,",
        "GPZDA,201531,04,13,2002,,", "GPZDA,201531,04,07,1979,,", "GPZDA,201531,04,07,2080,,",
        "GPZDA,201531,x,,,,",
    };

    uint32_t i;

    TEST_ASSERT_EQUAL_HEX32(NMEA_TIME | NMEA_DATE, take("GPZDA,201530.00,04,07,2002,00,00"));
    TEST_ASSERT_EQUAL_UINT8(20U, data.hour);
    TEST_ASSERT_EQUAL_UINT8(15U, data.minute);
    TEST_ASSERT_EQUAL_UINT8(30U, data.second);
    TEST_ASSERT_EQUAL_UINT8(4U, data.day);
    TEST_ASSERT_EQUAL_UINT8(7U, data.month);
    TEST_ASSERT_EQUAL_UINT16(2002U, data.year);

    for (i = 0U; i < (sizeof(bad) / sizeof(bad[0])); i++)
    {
        TEST_ASSERT_EQUAL_HEX32_MESSAGE(NMEA_TIME, take(bad[i]), bad[i]);
        TEST_ASSERT_EQUAL_UINT32(i + 1U, gps.data.errors);
        TEST_ASSERT_EQUAL_HEX32(NMEA_TIME | NMEA_DATE, data.valid);
        TEST_ASSERT_EQUAL_UINT8(4U, data.day);
        TEST_ASSERT_EQUAL_UINT8(7U, data.month);
        TEST_ASSERT_EQUAL_UINT16(2002U, data.year);
    }

    /* Before the receiver knows it, and one that knows only a part. */
    TEST_ASSERT_EQUAL_HEX32(NMEA_TIME | NMEA_DATE, take("GPZDA,201532,05,08,,,"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_TIME, data.valid);
    TEST_ASSERT_EQUAL_UINT8(4U, data.day);
    TEST_ASSERT_EQUAL_HEX32(NMEA_TIME | NMEA_DATE, take("GPZDA,,,,,,"));
    TEST_ASSERT_EQUAL_HEX32(0U, data.valid);

    /* The ends of the years. */
    TEST_ASSERT_EQUAL_HEX32(NMEA_TIME | NMEA_DATE, take("GPZDA,000000,01,01,1980,,"));
    TEST_ASSERT_EQUAL_UINT16(1980U, data.year);
    TEST_ASSERT_EQUAL_HEX32(NMEA_TIME | NMEA_DATE, take("GPZDA,235959,31,12,2079,,"));
    TEST_ASSERT_EQUAL_UINT16(2079U, data.year);
    TEST_ASSERT_EQUAL_UINT8(31U, data.day);
    TEST_ASSERT_EQUAL_UINT8(12U, data.month);
}

#endif /* NMEA_USE_GNSS */

#if NMEA_USE_ACCURACY

/*****************************************************************************************************/
/**
 * @brief GSA and GST.
 */
static void test_accuracy(void)
{
    /* With the system's number at the end, from NMEA 4.11 on. */
    TEST_ASSERT_EQUAL_HEX32(NMEA_DOP, take("GNGSA,A,3,80,71,73,79,69,,,,,,,,1.83,1.09,1.47,1"));
    TEST_ASSERT_EQUAL_UINT8(3U, data.fix_type);
    TEST_ASSERT_EQUAL_UINT16(183U, data.pdop);
    TEST_ASSERT_EQUAL_UINT16(147U, data.vdop);

    /* All twelve, and no more after the VDOP. */
    TEST_ASSERT_EQUAL_HEX32(NMEA_DOP, take("GPGSA,A,2,1,2,3,4,5,6,7,8,9,10,11,12,655.35,1.0,655.35"));
    TEST_ASSERT_EQUAL_UINT8(2U, data.fix_type);
    TEST_ASSERT_EQUAL_UINT16(65535U, data.pdop);
    TEST_ASSERT_EQUAL_UINT16(65535U, data.vdop);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);

    TEST_ASSERT_EQUAL_HEX32(0U, take("GPGSA,A,0,,,,,,,,,,,,,1.0,1.0,1.0"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("GPGSA,A,4,,,,,,,,,,,,,1.0,1.0,1.0"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("GPGSA,A,,,,,,,,,,,,,,1.0,1.0,1.0"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("GPGSA,A,3,,,,,,,,,,,,,655.36,1.0,1.0"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("GPGSA,A,3,,,,,,,,,,,,,1.0,1.0,-0.01"));
    TEST_ASSERT_EQUAL_UINT32(5U, gps.data.errors);
    TEST_ASSERT_EQUAL_UINT8(2U, data.fix_type);
    TEST_ASSERT_EQUAL_UINT16(65535U, data.pdop);

    /* No fix yet. */
    TEST_ASSERT_EQUAL_HEX32(NMEA_DOP, take("GPGSA,A,1,,,,,,,,,,,,,,,"));
    TEST_ASSERT_EQUAL_UINT8(1U, data.fix_type);
    TEST_ASSERT_EQUAL_UINT16(0U, data.pdop);
    TEST_ASSERT_EQUAL_UINT16(0U, data.vdop);

    TEST_ASSERT_EQUAL_HEX32(NMEA_ACCURACY, take("GPGST,024603.00,3.2,6.6,4.7,47.3,5.8,5.625,22.0"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_DOP | NMEA_ACCURACY, data.valid);
    TEST_ASSERT_EQUAL_UINT32(5800U, data.latitude_error);
    TEST_ASSERT_EQUAL_UINT32(5625U, data.longitude_error);
    TEST_ASSERT_EQUAL_UINT32(22000U, data.altitude_error);

    TEST_ASSERT_EQUAL_HEX32(0U, take("GPGST,024603.00,,,,,-0.001,1.0,1.0"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("GPGST,024603.00,,,,,1.0,-0.001,1.0"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("GPGST,024603.00,,,,,1.0,1.0,-0.001"));
    TEST_ASSERT_EQUAL_UINT32(8U, gps.data.errors);
    TEST_ASSERT_EQUAL_UINT32(5800U, data.latitude_error);

    TEST_ASSERT_EQUAL_HEX32(NMEA_ACCURACY, take("GPGST,024603.00,,,,,1.0,1.0,"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_DOP, data.valid);
    TEST_ASSERT_EQUAL_UINT32(5800U, data.latitude_error);
}

#endif /* NMEA_USE_ACCURACY */

#if NMEA_USE_SATELLITES

/*****************************************************************************************************/
/**
 * @brief Where a satellite is in the list, or NMEA_SATELLITES_MAX if it is not there.
 */
static uint32_t look(char system, uint8_t signal, uint16_t id)
{
    uint32_t found = NMEA_SATELLITES_MAX;
    uint32_t i;

    for (i = 0U; i < gps.sky.in_view; i++)
    {
        if ((gps.sky.view[i].system == system) && (gps.sky.view[i].signal == signal) &&
            (gps.sky.view[i].id == id))
        {
            TEST_ASSERT_EQUAL_UINT32_MESSAGE(NMEA_SATELLITES_MAX, found, "twice in the list");
            found = i;
        }
    }

    return found;
}

/*****************************************************************************************************/
/**
 * @brief Check one satellite of the list.
 */
static void check(char system, uint8_t signal, uint16_t id, int8_t elevation, uint16_t azimuth,
                  uint8_t snr)
{
    uint32_t i = look(system, signal, id);

    TEST_ASSERT_TRUE_MESSAGE(i < NMEA_SATELLITES_MAX, "not in the list");
    TEST_ASSERT_EQUAL_INT8(elevation, gps.sky.view[i].elevation);
    TEST_ASSERT_EQUAL_UINT16(azimuth, gps.sky.view[i].azimuth);
    TEST_ASSERT_EQUAL_UINT8(snr, gps.sky.view[i].snr);
}

/*****************************************************************************************************/
/**
 * @brief A set of three, and the next one, which drops the satellites that have gone.
 */
static void test_a_set_of_satellites(void)
{
    /* Nothing is said before the set is whole. */
    TEST_ASSERT_EQUAL_HEX32(0U, take("GPGSV,3,1,11,03,03,111,00,04,15,270,00,06,01,010,00,13,06,292,00"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("GPGSV,3,2,11,14,25,170,00,16,57,208,39,18,67,296,40,19,40,246,00"));
    TEST_ASSERT_EQUAL_HEX32(0U, data.valid);
    TEST_ASSERT_EQUAL_HEX32(NMEA_SATELLITES, take("GPGSV,3,3,11,22,42,067,42,24,14,311,43,27,05,244,00,,,,"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_SATELLITES, data.valid);
    TEST_ASSERT_EQUAL_UINT8(11U, gps.sky.in_view);
    check('P', 0U, 3U, 3, 111U, 0U);
    check('P', 0U, 13U, 6, 292U, 0U);
    check('P', 0U, 16U, 57, 208U, 39U);
    check('P', 0U, 19U, 40, 246U, 0U);
    check('P', 0U, 22U, 42, 67U, 42U);
    check('P', 0U, 27U, 5, 244U, 0U);

    /* One moved, one new with no place yet, and the rest gone. The last snr is
       left out here with its comma. */
    TEST_ASSERT_EQUAL_HEX32(NMEA_SATELLITES, take("GPGSV,1,1,03,16,58,209,41,30,,,22,27,-1,359"));
    TEST_ASSERT_EQUAL_UINT8(3U, gps.sky.in_view);
    check('P', 0U, 16U, 58, 209U, 41U);
    check('P', 0U, 30U, 0, 0U, 22U);
    check('P', 0U, 27U, -1, 359U, 0U);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);
}

/*****************************************************************************************************/
/**
 * @brief Each system, and each band of it, is a set of its own.
 */
static void test_systems_and_bands(void)
{
    (void)take("GPGSV,1,1,01,05,10,020,30,1");
    (void)take("GPGSV,1,1,02,05,10,020,31,6,06,11,021,32,6");
    (void)take("GPGSV,1,1,02,05,10,020,31,06,11,021,32,6");
    (void)take("GLGSV,1,1,01,05,12,022,33,1");
    (void)take("GAGSV,1,1,01,05,13,023,34,7");
    (void)take("BDGSV,1,1,01,05,14,024,35");
    TEST_ASSERT_EQUAL_HEX32(NMEA_SATELLITES, take("GBGSV,1,1,01,401,15,025,36,B"));
    check('P', 1U, 5U, 10, 20U, 30U);
    check('P', 6U, 5U, 10, 20U, 31U);
    check('P', 6U, 6U, 11, 21U, 32U);
    check('L', 1U, 5U, 12, 22U, 33U);
    check('A', 7U, 5U, 13, 23U, 34U);
    check('B', 0U, 5U, 14, 24U, 35U);
    check('B', 11U, 401U, 15, 25U, 36U);
    TEST_ASSERT_EQUAL_UINT32(0U, look('P', 1U, 5U));

    /* Four satellites and a band, the most fields of any sentence. */
    (void)take("GIGSV,1,1,04,01,1,1,1,02,2,2,2,03,3,3,3,04,44,144,40,5");
    check('I', 5U, 4U, 44, 144U, 40U);
    (void)take("GIGSV,1,1,00,5");
    TEST_ASSERT_EQUAL_UINT32(NMEA_SATELLITES_MAX, look('I', 5U, 4U));

    /* A satellite gone from one band stays in the others. */
    (void)take("GPGSV,1,1,01,06,11,021,32,6");
    TEST_ASSERT_EQUAL_UINT32(NMEA_SATELLITES_MAX, look('P', 6U, 5U));
    check('P', 1U, 5U, 10, 20U, 30U);
    check('L', 1U, 5U, 12, 22U, 33U);

    /* None in one band, then none in any. */
    TEST_ASSERT_EQUAL_HEX32(NMEA_SATELLITES, take("GPGSV,1,1,00,6"));
    TEST_ASSERT_EQUAL_UINT32(NMEA_SATELLITES_MAX, look('P', 6U, 6U));
    check('P', 1U, 5U, 10, 20U, 30U);
    TEST_ASSERT_EQUAL_HEX32(NMEA_SATELLITES, take("GPGSV,1,1,00"));
    TEST_ASSERT_EQUAL_UINT32(NMEA_SATELLITES_MAX, look('P', 1U, 5U));
    check('L', 1U, 5U, 12, 22U, 33U);
    check('A', 7U, 5U, 13, 23U, 34U);
    TEST_ASSERT_EQUAL_HEX32(NMEA_SATELLITES, take("GBGSV,1,1,00,0"));
    TEST_ASSERT_EQUAL_UINT8(2U, gps.sky.in_view);
}

/*****************************************************************************************************/
/**
 * @brief With a sentence of a set lost, no satellite is dropped for it and nothing is said.
 */
static void test_a_set_with_a_hole(void)
{
    (void)take("GPGSV,1,1,04,01,10,010,10,02,20,020,20,03,30,030,30,04,40,040,40");

    /* The second of three is lost. */
    TEST_ASSERT_EQUAL_HEX32(0U, take("GPGSV,3,1,09,01,11,011,11"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("GPGSV,3,3,09,09,50,050,50"));
    TEST_ASSERT_EQUAL_UINT8(5U, gps.sky.in_view);
    check('P', 0U, 1U, 11, 11U, 11U);
    check('P', 0U, 2U, 20, 20U, 20U);
    check('P', 0U, 9U, 50, 50U, 50U);

    /* The first is. */
    TEST_ASSERT_EQUAL_HEX32(0U, take("GPGSV,2,2,01,09,51,051,51"));
    TEST_ASSERT_EQUAL_UINT8(5U, gps.sky.in_view);

    /* The last is, and the next set is whole. */
    TEST_ASSERT_EQUAL_HEX32(0U, take("GPGSV,2,1,02,02,21,021,21"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("GPGSV,2,1,02,03,31,031,31"));
    TEST_ASSERT_EQUAL_UINT8(5U, gps.sky.in_view);
    TEST_ASSERT_EQUAL_HEX32(NMEA_SATELLITES, take("GPGSV,2,2,02,09,52,052,52"));
    TEST_ASSERT_EQUAL_UINT8(2U, gps.sky.in_view);
    check('P', 0U, 3U, 31, 31U, 31U);
    check('P', 0U, 9U, 52, 52U, 52U);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);
}

/*****************************************************************************************************/
/**
 * @brief What does not read is dropped, satellite by satellite.
 */
static void test_satellites_that_do_not_read(void)
{
    /* The ends of each value. */
    TEST_ASSERT_EQUAL_HEX32(NMEA_SATELLITES,
                            take("GPGSV,1,1,02,65535,90,360,99,00,-90,000,00"));
    check('P', 0U, 65535U, 90, 360U, 99U);
    check('P', 0U, 0U, -90, 0U, 0U);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);

    TEST_ASSERT_EQUAL_HEX32(NMEA_SATELLITES,
                            take("GPGSV,1,1,04,x,1,1,1,02,91,1,1,03,-91,1,1,04,1,361,1"));
    TEST_ASSERT_EQUAL_UINT8(0U, gps.sky.in_view);
    TEST_ASSERT_EQUAL_UINT32(4U, gps.data.errors);
    (void)take("GPGSV,1,1,04,05,1,-1,1,06,1,1,100,07,1,1,-1,65536,1,1,1");
    TEST_ASSERT_EQUAL_UINT8(0U, gps.sky.in_view);
    TEST_ASSERT_EQUAL_UINT32(8U, gps.data.errors);

    /* No set at all. */
    TEST_ASSERT_EQUAL_HEX32(0U, take("GPGSV,0,0,01,01,1,1,1"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("GPGSV,1,2,01,01,1,1,1"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("GPGSV,1,0,01,01,1,1,1"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("GPGSV,,1,01,01,1,1,1"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("GPGSV,1,,01,01,1,1,1"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("GPGSV"));
    TEST_ASSERT_EQUAL_UINT32(14U, gps.data.errors);
    TEST_ASSERT_EQUAL_UINT8(0U, gps.sky.in_view);
}

/*****************************************************************************************************/
/**
 * @brief With the list full, one more satellite is left out, and the rest are kept up to date.
 */
static void test_a_full_list(void)
{
    char     body[60];
    uint32_t i;

    for (i = 1U; i <= (NMEA_SATELLITES_MAX + 2U); i++)
    {
        /* One satellite to a system, as many as it takes. */
        (void)snprintf(body, sizeof(body), "G%cGSV,1,1,01,%lu,10,020,30,%lX", (int)('A' + (i / 16U)),
                       (unsigned long)i, (unsigned long)(i % 16U));
        TEST_ASSERT_EQUAL_HEX32(NMEA_SATELLITES, take(body));
        TEST_ASSERT_EQUAL_UINT8((i < NMEA_SATELLITES_MAX) ? i : NMEA_SATELLITES_MAX, gps.sky.in_view);
    }

    (void)take("GAGSV,1,1,01,1,11,021,31,1");
    check('A', 1U, 1U, 11, 21U, 31U);
    TEST_ASSERT_EQUAL_UINT8(NMEA_SATELLITES_MAX, gps.sky.in_view);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);

    /* One gone makes room for another. */
    (void)take("GAGSV,1,1,00,1");
    (void)take("GZGSV,1,1,01,77,12,022,32");
    check('Z', 0U, 77U, 12, 22U, 32U);
    TEST_ASSERT_EQUAL_UINT8(NMEA_SATELLITES_MAX, gps.sky.in_view);
}

#endif /* NMEA_USE_SATELLITES */

#if NMEA_USE_HEADING

/*****************************************************************************************************/
/**
 * @brief HDG: the sensor's heading put right by the deviation, and the variation.
 */
static void test_hdg(void)
{
    const uint32_t bits = NMEA_HEADING_MAGNETIC | NMEA_VARIATION;

    TEST_ASSERT_EQUAL_HEX32(bits, take("HCHDG,101.1,,,7.1,W"));
    TEST_ASSERT_EQUAL_HEX32(bits, data.valid);
    TEST_ASSERT_EQUAL_UINT16(10110U, data.heading_magnetic);
    TEST_ASSERT_EQUAL_INT16(-710, data.variation);

    /* Round north, both ways. */
    TEST_ASSERT_EQUAL_HEX32(bits, take("HCHDG,1.0,2.5,W,12.6,E"));
    TEST_ASSERT_EQUAL_UINT16(35850U, data.heading_magnetic);
    TEST_ASSERT_EQUAL_INT16(1260, data.variation);
    TEST_ASSERT_EQUAL_HEX32(bits, take("HCHDG,359.5,180.0,E,180.0,W"));
    TEST_ASSERT_EQUAL_UINT16(17950U, data.heading_magnetic);
    TEST_ASSERT_EQUAL_INT16(-18000, data.variation);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);

    /* A deviation that does not read takes its heading with it. */
    TEST_ASSERT_EQUAL_HEX32(NMEA_VARIATION, take("HCHDG,10.0,180.01,E,1.0,E"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_VARIATION, take("HCHDG,10.0,1.0,,1.0,E"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_MAGNETIC, take("HCHDG,10.0,,,1.0,X"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_MAGNETIC, take("HCHDG,11.0,,,-1.0,E"));
    TEST_ASSERT_EQUAL_UINT32(4U, gps.data.errors);
    TEST_ASSERT_EQUAL_UINT16(1100U, data.heading_magnetic);
    TEST_ASSERT_EQUAL_INT16(100, data.variation);

    TEST_ASSERT_EQUAL_HEX32(bits, take("HCHDG,12.0,,,,"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_MAGNETIC, data.valid);
    TEST_ASSERT_EQUAL_HEX32(bits, take("HCHDG,,1.0,E,1.0,E"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_VARIATION, data.valid);
}

/*****************************************************************************************************/
/**
 * @brief THS, ROT and RSA, which say themselves whether they hold.
 */
static void test_ths_rot_and_rsa(void)
{
    TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_TRUE, take("HETHS,274.07,A"));
    TEST_ASSERT_EQUAL_UINT16(27407U, data.heading_true);
    TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_TRUE, take("HETHS,100.0,V"));
    TEST_ASSERT_EQUAL_HEX32(0U, data.valid);
    TEST_ASSERT_EQUAL_UINT16(27407U, data.heading_true);

    TEST_ASSERT_EQUAL_HEX32(NMEA_TURN, take("HEROT,-35.6,A"));
    TEST_ASSERT_EQUAL_INT32(-3560, data.turn);
    TEST_ASSERT_EQUAL_HEX32(NMEA_TURN, take("HEROT,720.5,A"));
    TEST_ASSERT_EQUAL_INT32(72050, data.turn);
    TEST_ASSERT_EQUAL_HEX32(NMEA_TURN, data.valid);
    TEST_ASSERT_EQUAL_HEX32(NMEA_TURN, take("HEROT,1.0,V"));
    TEST_ASSERT_EQUAL_HEX32(0U, data.valid);
    TEST_ASSERT_EQUAL_INT32(72050, data.turn);

    TEST_ASSERT_EQUAL_HEX32(NMEA_RUDDER, take("AGRSA,-5.5,A,,V"));
    TEST_ASSERT_EQUAL_INT16(-550, data.rudder);
    TEST_ASSERT_EQUAL_HEX32(NMEA_RUDDER, data.valid);
    TEST_ASSERT_EQUAL_HEX32(NMEA_RUDDER, take("AGRSA,9.0,V,1.0,A"));
    TEST_ASSERT_EQUAL_HEX32(0U, data.valid);
    TEST_ASSERT_EQUAL_INT16(-550, data.rudder);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);
}

#endif /* NMEA_USE_HEADING */

#if NMEA_USE_WATER

/*****************************************************************************************************/
/**
 * @brief DBT, VHW and VLW.
 */
static void test_water(void)
{
    (void)take("SDDPT,4.5,0.3");
    TEST_ASSERT_EQUAL_HEX32(NMEA_DEPTH, take("SDDBT,7.7,f,2.345,M,1.3,F"));
    TEST_ASSERT_EQUAL_UINT32(2345U, data.depth);
    TEST_ASSERT_EQUAL_INT32(300, data.depth_offset);
    TEST_ASSERT_EQUAL_HEX32(NMEA_DEPTH, take("SDDBT,,f,22.5,M,,F"));
    TEST_ASSERT_EQUAL_UINT32(22500U, data.depth);
    TEST_ASSERT_EQUAL_HEX32(NMEA_DEPTH, take("SDDBT,,f,,M,,F"));
    TEST_ASSERT_EQUAL_HEX32(0U, data.valid);

    /* 5.5 knots is 2829.4 mm/s. */
    TEST_ASSERT_EQUAL_HEX32(NMEA_WATER_SPEED, take("VWVHW,245.1,T,245.1,M,5.5,N,10.2,K"));
    TEST_ASSERT_EQUAL_UINT32(2829U, data.water_speed);

    /* 2.8 nautical miles is 5185.6 m, and half a one 926. */
    TEST_ASSERT_EQUAL_HEX32(NMEA_WATER_DISTANCE | NMEA_WATER_TRIP, take("VWVLW,2.8,N,0.5,N"));
    TEST_ASSERT_EQUAL_UINT32(5186U, data.water_distance);
    TEST_ASSERT_EQUAL_UINT32(926U, data.water_trip);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);

    /* The most it takes: a million miles. */
    TEST_ASSERT_EQUAL_HEX32(NMEA_WATER_DISTANCE | NMEA_WATER_TRIP, take("VWVLW,1000000,N,,N"));
    TEST_ASSERT_EQUAL_UINT32(1852000000U, data.water_distance);
    TEST_ASSERT_EQUAL_HEX32(NMEA_WATER_SPEED | NMEA_WATER_DISTANCE, data.valid);
    TEST_ASSERT_EQUAL_HEX32(NMEA_WATER_TRIP, take("VWVLW,1000000.001,N,1.0,N"));
    TEST_ASSERT_EQUAL_UINT32(1U, gps.data.errors);
}

#endif /* NMEA_USE_WATER */

#if NMEA_USE_WIND

/*****************************************************************************************************/
/**
 * @brief MWV, in each of its units and against both references, and MWD.
 */
static void test_wind(void)
{
    /* 10 km/h is 2777.8 mm/s. */
    TEST_ASSERT_EQUAL_HEX32(NMEA_WIND_APPARENT, take("WIMWV,214.8,R,10,K,A"));
    TEST_ASSERT_EQUAL_UINT32(2778U, data.wind_apparent.speed);
    TEST_ASSERT_EQUAL_UINT16(21480U, data.wind_apparent.angle);

    /* 10 knots is 5144.4 mm/s, and 10 miles an hour 4470.4. */
    TEST_ASSERT_EQUAL_HEX32(NMEA_WIND_TRUE, take("WIMWV,45,T,10,N,A"));
    TEST_ASSERT_EQUAL_UINT32(5144U, data.wind_true.speed);
    TEST_ASSERT_EQUAL_UINT16(4500U, data.wind_true.angle);
    TEST_ASSERT_EQUAL_HEX32(NMEA_WIND_TRUE, take("WIMWV,46,T,10,S,A"));
    TEST_ASSERT_EQUAL_UINT32(4470U, data.wind_true.speed);
    TEST_ASSERT_EQUAL_HEX32(NMEA_WIND_TRUE, take("WIMWV,47,T,12.345,M,A"));
    TEST_ASSERT_EQUAL_UINT32(12345U, data.wind_true.speed);
    TEST_ASSERT_EQUAL_UINT32(2778U, data.wind_apparent.speed);

    /* 12.4 knots is 6379.1 mm/s. */
    TEST_ASSERT_EQUAL_HEX32(NMEA_WIND_GROUND, take("WIMWD,270.0,T,268.0,M,12.4,N,6.4,M"));
    TEST_ASSERT_EQUAL_UINT32(6379U, data.wind_ground.speed);
    TEST_ASSERT_EQUAL_UINT16(27000U, data.wind_ground.angle);
    TEST_ASSERT_EQUAL_HEX32(NMEA_WIND_APPARENT | NMEA_WIND_TRUE | NMEA_WIND_GROUND, data.valid);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);

    /* No such unit or none, no such reference, or an angle past the circle. */
    TEST_ASSERT_EQUAL_HEX32(0U, take("WIMWV,1,T,1.0,X,A"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("WIMWV,1,T,1.0,,A"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("WIMWV,1,X,1.0,M,A"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("WIMWV,360.01,T,1.0,M,A"));
    TEST_ASSERT_EQUAL_UINT32(4U, gps.data.errors);
    TEST_ASSERT_EQUAL_UINT32(12345U, data.wind_true.speed);
    TEST_ASSERT_EQUAL_UINT16(4700U, data.wind_true.angle);

    /* Void, and no wind to speak of. */
    TEST_ASSERT_EQUAL_HEX32(NMEA_WIND_TRUE, take("WIMWV,1,T,1.0,M,V"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_WIND_APPARENT | NMEA_WIND_GROUND, data.valid);
    TEST_ASSERT_EQUAL_HEX32(NMEA_WIND_APPARENT, take("WIMWV,,R,,,A"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_WIND_GROUND, data.valid);
    TEST_ASSERT_EQUAL_HEX32(NMEA_WIND_GROUND, take("WIMWD,,T,,M,1.0,N,,M"));
    TEST_ASSERT_EQUAL_HEX32(0U, data.valid);
    TEST_ASSERT_EQUAL_UINT32(6379U, data.wind_ground.speed);
    TEST_ASSERT_EQUAL_UINT32(4U, gps.data.errors);
}

#endif /* NMEA_USE_WIND */

#if NMEA_USE_WEATHER

/*****************************************************************************************************/
/**
 * @brief MDA, each value of which comes and goes by itself.
 */
static void test_weather(void)
{
    const uint32_t bits = NMEA_PRESSURE | NMEA_AIR_TEMPERATURE | NMEA_HUMIDITY | NMEA_DEW_POINT;

    TEST_ASSERT_EQUAL_HEX32(bits, take("WIMDA,29.92,I,1.01325,B,-21.5,C,18.0,C,45.2,12.0,-9.1,C,,,,,,,,"));
    TEST_ASSERT_EQUAL_HEX32(bits, data.valid);
    TEST_ASSERT_EQUAL_UINT32(101325U, data.pressure);
    TEST_ASSERT_EQUAL_INT16(-2150, data.air_temperature);
    TEST_ASSERT_EQUAL_UINT16(4520U, data.humidity);
    TEST_ASSERT_EQUAL_INT16(-910, data.dew_point);

    TEST_ASSERT_EQUAL_HEX32(bits, take("WIMDA,,I,0.98,B,,C,,,100.0,,,C"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_PRESSURE | NMEA_HUMIDITY, data.valid);
    TEST_ASSERT_EQUAL_UINT32(98000U, data.pressure);
    TEST_ASSERT_EQUAL_UINT16(10000U, data.humidity);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);

    TEST_ASSERT_EQUAL_HEX32(NMEA_AIR_TEMPERATURE | NMEA_DEW_POINT,
                            take("WIMDA,,I,-0.1,B,1.0,C,,,100.01,,2.0,C"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_AIR_TEMPERATURE | NMEA_DEW_POINT,
                            take("WIMDA,,I,1.0x,B,1.0,C,,,-0.01,,2.0,C"));
    TEST_ASSERT_EQUAL_UINT32(4U, gps.data.errors);
    TEST_ASSERT_EQUAL_UINT32(98000U, data.pressure);
    TEST_ASSERT_EQUAL_UINT16(10000U, data.humidity);
}

#endif /* NMEA_USE_WEATHER */

#if NMEA_USE_ROUTE

/*****************************************************************************************************/
/**
 * @brief RMB.
 */
static void test_route(void)
{
    const uint32_t bits = NMEA_CROSS_TRACK | NMEA_WAYPOINT;

    /* 0.66 nautical miles is 1222.3 m and 1.3 of them 2407.6. Half a knot is
       257.2 mm/s. */
    TEST_ASSERT_EQUAL_HEX32(bits, take("GPRMB,A,0.66,L,003,004,4917.24,N,12309.57,W,001.3,052.5,000.5,V"));
    TEST_ASSERT_EQUAL_HEX32(bits, data.valid);
    TEST_ASSERT_EQUAL_INT32(-1222, data.cross_track);
    TEST_ASSERT_EQUAL_INT32(492873333, data.waypoint_latitude);
    TEST_ASSERT_EQUAL_INT32(-1231595000, data.waypoint_longitude);
    TEST_ASSERT_EQUAL_UINT32(2408U, data.waypoint_distance);
    TEST_ASSERT_EQUAL_UINT16(5250U, data.waypoint_bearing);
    TEST_ASSERT_EQUAL_INT32(257, data.waypoint_speed);
    TEST_ASSERT_FALSE(data.waypoint_arrived);

    /* To the right, past it and going away. */
    TEST_ASSERT_EQUAL_HEX32(bits, take("GPRMB,A,0.10,R,,,0100.00,S,00200.00,E,0.0,0,-10.0,A,D"));
    TEST_ASSERT_EQUAL_INT32(185, data.cross_track);
    TEST_ASSERT_EQUAL_INT32(-10000000, data.waypoint_latitude);
    TEST_ASSERT_EQUAL_INT32(20000000, data.waypoint_longitude);
    TEST_ASSERT_EQUAL_INT32(-5144, data.waypoint_speed);
    TEST_ASSERT_TRUE(data.waypoint_arrived);

    /* No speed to speak of. */
    TEST_ASSERT_EQUAL_HEX32(bits, take("GPRMB,A,0.10,R,,,0100.00,S,00200.00,E,1.0,0,,V"));
    TEST_ASSERT_EQUAL_HEX32(bits, data.valid);
    TEST_ASSERT_EQUAL_INT32(0, data.waypoint_speed);
    TEST_ASSERT_EQUAL_UINT32(1852U, data.waypoint_distance);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);

    /* Each half by itself. */
    TEST_ASSERT_EQUAL_HEX32(NMEA_WAYPOINT, take("GPRMB,A,0.20,X,,,0100.00,S,00200.00,E,2.0,0,1.0,V"));
    TEST_ASSERT_EQUAL_INT32(185, data.cross_track);
    TEST_ASSERT_EQUAL_UINT32(3704U, data.waypoint_distance);
    TEST_ASSERT_EQUAL_HEX32(NMEA_CROSS_TRACK, take("GPRMB,A,0.0,R,,,0100.00,X,00200.00,E,1,0,1.0,V"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_CROSS_TRACK, take("GPRMB,A,0.0,R,,,0100.00,S,00200.00,E,-1,0,1.0,V"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_CROSS_TRACK, take("GPRMB,A,0.0,R,,,0100.00,S,00200.00,E,1,361,1.0,V"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_CROSS_TRACK, take("GPRMB,A,0.0,R,,,0100.00,S,00200.00,E,1,0,--1.0,V"));
    TEST_ASSERT_EQUAL_UINT32(5U, gps.data.errors);
    TEST_ASSERT_EQUAL_UINT32(3704U, data.waypoint_distance);
    TEST_ASSERT_EQUAL_INT32(0, data.cross_track);

    /* No waypoint set, and void. */
    TEST_ASSERT_EQUAL_HEX32(bits, take("GPRMB,A,0.0,L,,,,,,,,,,V"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_CROSS_TRACK, data.valid);
    TEST_ASSERT_EQUAL_HEX32(bits, take("GPRMB,V,0.66,L,003,004,4917.24,N,12309.57,W,001.3,052.5,000.5,V"));
    TEST_ASSERT_EQUAL_HEX32(0U, data.valid);
    TEST_ASSERT_EQUAL_INT32(0, data.cross_track);
    TEST_ASSERT_EQUAL_UINT32(5U, gps.data.errors);
}

#endif /* NMEA_USE_ROUTE */

/*
 * ****************************************************************************************************
 * Main
 * ****************************************************************************************************
*/

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_every_sentence);
#if NMEA_USE_GNSS
    RUN_TEST(test_gns);
    RUN_TEST(test_gll_and_vtg);
    RUN_TEST(test_zda);
#endif
#if NMEA_USE_ACCURACY
    RUN_TEST(test_accuracy);
#endif
#if NMEA_USE_SATELLITES
    RUN_TEST(test_a_set_of_satellites);
    RUN_TEST(test_systems_and_bands);
    RUN_TEST(test_a_set_with_a_hole);
    RUN_TEST(test_satellites_that_do_not_read);
    RUN_TEST(test_a_full_list);
#endif
#if NMEA_USE_HEADING
    RUN_TEST(test_hdg);
    RUN_TEST(test_ths_rot_and_rsa);
#endif
#if NMEA_USE_WATER
    RUN_TEST(test_water);
#endif
#if NMEA_USE_WIND
    RUN_TEST(test_wind);
#endif
#if NMEA_USE_WEATHER
    RUN_TEST(test_weather);
#endif
#if NMEA_USE_ROUTE
    RUN_TEST(test_route);
#endif
    return UNITY_END();
}
