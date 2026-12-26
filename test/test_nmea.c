/**
 * @file        test_nmea.c
 * @brief       Host unit tests for nmea, over a UART and a DMA the tests make up.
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
 * @note        The DMA writes each byte the line brings into the memory the
 *              library gave it, and gives the events the HAL gives, through
 *              nmea_irq() as the callback would: half way, at the end, and when
 *              the line goes idle after the bytes a test sends. A circular DMA
 *              goes on from the start of memory. One that is not stops at the
 *              end and at every idle line, as the HAL stops it, and so does an
 *              error on the line. Bytes that come while nothing receives are
 *              counted as lost.
 */

/*
 * ****************************************************************************************************
 * Includes
 * ****************************************************************************************************
*/

#include <math.h>
#include <setjmp.h>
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

/* Every argument that is a pointer, each tried with a NULL. */
#define NULL_CALLS          6

/* The bits a GGA and an RMC speak of. */
#define GGA_BITS            (NMEA_TIME | NMEA_FIX | NMEA_POSITION | NMEA_ALTITUDE)
#define RMC_BITS            (NMEA_TIME | NMEA_DATE | NMEA_POSITION | NMEA_SPEED | NMEA_COURSE)

/* The sentences the NMEA 0183 standard gives as its examples. */
#define GGA                 "GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,"
#define RMC                 "GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W"

/*
 * ****************************************************************************************************
 * Variables
 * ****************************************************************************************************
*/

static nmea_t             gps;
static nmea_data_t        data;
static uint8_t            memory[128];
static DMA_HandleTypeDef  hdma;
static UART_HandleTypeDef huart;

/* The DMA. */
static uint8_t           *dma_memory;
static uint16_t           dma_size;
static uint16_t           dma_at;
static bool               circular;
static uint32_t           lost;
static uint32_t           events;

/* The HAL's answers, and what it was asked. */
static HAL_StatusTypeDef  start_answer;
static uint32_t           starts;
static uint32_t           aborts;

/* assert_param() */
static jmp_buf            assert_jump;
static bool               assert_expected;
static uint32_t           asserts;

/*
 * ****************************************************************************************************
 * The model
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief An event of the HAL, handed on as HAL_UARTEx_RxEventCallback() would.
 */
static void event(uint16_t size)
{
    events++;
    nmea_irq(&gps, size);
}

/*****************************************************************************************************/
/**
 * @brief One byte from the line.
 */
static void receive_byte(uint8_t byte)
{
    if (huart.RxState != HAL_UART_STATE_BUSY_RX)
    {
        lost++;
    }
    else
    {
        dma_memory[dma_at] = byte;
        dma_at++;

        if (dma_at == (dma_size / 2U))
        {
            event(dma_at);
        }
        else if (dma_at == dma_size)
        {
            /* A DMA that is not circular ends here, and the HAL with it. */
            if (!circular)
            {
                huart.RxState = HAL_UART_STATE_READY;
            }

            dma_at = 0U;
            event(dma_size);
        }
        else
        {
            /* On it goes. */
        }
    }
}

/*****************************************************************************************************/
/**
 * @brief The line goes idle. The HAL tells of it part way through memory only.
 */
static void idle(void)
{
    if ((huart.RxState == HAL_UART_STATE_BUSY_RX) && (dma_at != 0U))
    {
        if (!circular)
        {
            huart.RxState = HAL_UART_STATE_READY;
        }

        event(dma_at);
    }
}

/*****************************************************************************************************/
/**
 * @brief Bytes from the line, then an idle line.
 */
static void receive(const char *text)
{
    const char *c;

    for (c = text; *c != '\0'; c++)
    {
        receive_byte((uint8_t)*c);
    }

    idle();
}

/*****************************************************************************************************/
/**
 * @brief The checksum of what goes between $ and *.
 */
static uint8_t checksum(const char *body)
{
    uint8_t     sum = 0U;
    const char *c;

    for (c = body; *c != '\0'; c++)
    {
        sum ^= (uint8_t)*c;
    }

    return sum;
}

/*****************************************************************************************************/
/**
 * @brief A whole sentence, $, body, * and its checksum, and its line end.
 */
static void send(const char *body)
{
    char text[200];

    (void)snprintf(text, sizeof(text), "$%s*%02X\r\n", body, checksum(body));
    receive(text);
}

/*****************************************************************************************************/
/**
 * @brief Send one sentence and read it, and return what nmea_read() said.
 */
static uint32_t take(const char *body)
{
    send(body);

    return nmea_read(&gps, &data);
}

/*****************************************************************************************************/
/**
 * @brief nmea_init() on the test's UART and memory, as it should work.
 */
static void start(void)
{
    TEST_ASSERT_EQUAL(NMEA_ERR_NONE, nmea_init(&gps, &huart, memory, sizeof(memory)));
}

/*****************************************************************************************************/
/**
 * @brief The latitude or longitude of a degree and a hundred thousandth of a minute, as the
 *        equation gives it.
 */
static int32_t exact(int32_t degrees, int32_t minutes)
{
    return (int32_t)llround(((double)degrees + ((double)minutes / 6000000.0)) * 1e7);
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

    asserts++;

    if (!assert_expected)
    {
        TEST_FAIL_MESSAGE("assert_param failed");
    }

    longjmp(assert_jump, 1);
}

HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *uart, uint8_t *pData,
                                               uint16_t Size)
{
    HAL_StatusTypeDef status = start_answer;

    TEST_ASSERT_EQUAL_PTR(&huart, uart);
    starts++;

    if ((status == HAL_OK) && (uart->RxState != HAL_UART_STATE_READY))
    {
        status = HAL_BUSY;
    }

    if (status == HAL_OK)
    {
        dma_memory    = pData;
        dma_size      = Size;
        dma_at        = 0U;
        uart->RxState = HAL_UART_STATE_BUSY_RX;
    }

    return status;
}

HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *uart)
{
    TEST_ASSERT_EQUAL_PTR(&huart, uart);
    aborts++;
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
    memset(&gps, 0, sizeof(gps));
    memset(&data, 0, sizeof(data));
    memset(memory, 0, sizeof(memory));

    huart.hdmarx  = &hdma;
    huart.RxState = HAL_UART_STATE_READY;

    dma_memory      = NULL;
    dma_size        = 0U;
    dma_at          = 0U;
    circular        = true;
    lost            = 0U;
    events          = 0U;
    start_answer    = HAL_OK;
    starts          = 0U;
    aborts          = 0U;
    assert_expected = false;
    asserts         = 0U;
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
 * @brief init clears the handle, stops what ran, and starts the DMA into the memory given.
 */
static void test_init_starts_the_dma(void)
{
    memset(&gps, 0xA5, sizeof(gps));
    start();

    TEST_ASSERT_EQUAL_UINT32(1U, aborts);
    TEST_ASSERT_EQUAL_UINT32(1U, starts);
    TEST_ASSERT_EQUAL_PTR(memory, dma_memory);
    TEST_ASSERT_EQUAL_UINT16(sizeof(memory), dma_size);
    TEST_ASSERT_EQUAL_UINT32(HAL_UART_STATE_BUSY_RX, huart.RxState);

    TEST_ASSERT_EQUAL_PTR(&huart, gps.priv.huart);
    TEST_ASSERT_EQUAL_PTR(memory, gps.priv.memory);
    TEST_ASSERT_EQUAL_UINT16(sizeof(memory), gps.priv.size);
    TEST_ASSERT_EQUAL_UINT16(0U, gps.priv.head);
    TEST_ASSERT_EQUAL_UINT16(0U, gps.priv.tail);
    TEST_ASSERT_EQUAL_UINT16(0U, gps.priv.start);
    TEST_ASSERT_EQUAL_UINT8(0U, gps.priv.length);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.priv.fresh);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.sentences);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.valid);
    TEST_ASSERT_EQUAL_INT32(0, gps.data.latitude);
    TEST_ASSERT_EQUAL_UINT8(0U, gps.data.hour);

    /* Nothing came yet. */
    memset(&data, 0xA5, sizeof(data));
    TEST_ASSERT_EQUAL_UINT32(0U, nmea_read(&gps, &data));
    TEST_ASSERT_EQUAL_UINT32(0U, data.valid);
    TEST_ASSERT_EQUAL_INT32(0, data.latitude);
    TEST_ASSERT_EQUAL_UINT32(1U, starts);
}

/*****************************************************************************************************/
/**
 * @brief init refuses a small memory, a UART with no DMA, and what the HAL refuses.
 */
static void test_init_refuses_what_cannot_work(void)
{
    gps.priv.huart = &huart;
    TEST_ASSERT_EQUAL(NMEA_ERR_INVALID,
                      nmea_init(&gps, &huart, memory, (uint16_t)(NMEA_SIZE_MIN - 1U)));
    TEST_ASSERT_NULL(gps.priv.huart);
    TEST_ASSERT_EQUAL_UINT32(0U, starts);
    TEST_ASSERT_EQUAL_UINT32(0U, aborts);

    /* What does not work takes no event, and reads as nothing. */
    receive("$GPHDT,1.0,T*00\r\n");
    memcpy(memory, "$GPHDT", 6U);
    nmea_irq(&gps, 5U);
    TEST_ASSERT_EQUAL_UINT16(0U, gps.priv.head);
    memset(&data, 0xA5, sizeof(data));
    TEST_ASSERT_EQUAL_UINT32(0U, nmea_read(&gps, &data));
    TEST_ASSERT_EQUAL_UINT8(0U, gps.priv.length);
    TEST_ASSERT_EQUAL_UINT16(0U, gps.priv.tail);
    TEST_ASSERT_EQUAL_UINT32(0U, data.valid);
    TEST_ASSERT_EQUAL_UINT16(0U, data.heading_true);
    TEST_ASSERT_EQUAL_UINT32(0U, starts);

    huart.hdmarx = NULL;
    TEST_ASSERT_EQUAL(NMEA_ERR_INVALID, nmea_init(&gps, &huart, memory, sizeof(memory)));
    TEST_ASSERT_EQUAL_UINT32(0U, starts);

    huart.hdmarx   = &hdma;
    start_answer   = HAL_ERROR;
    gps.priv.huart = &huart;
    TEST_ASSERT_EQUAL(NMEA_ERR_HAL, nmea_init(&gps, &huart, memory, sizeof(memory)));
    TEST_ASSERT_NULL(gps.priv.huart);
    TEST_ASSERT_EQUAL_UINT32(1U, starts);
    nmea_irq(&gps, 5U);
    TEST_ASSERT_EQUAL_UINT16(0U, gps.priv.head);

    /* The smallest memory there may be. */
    start_answer = HAL_OK;
    TEST_ASSERT_EQUAL(NMEA_ERR_NONE, nmea_init(&gps, &huart, memory, NMEA_SIZE_MIN));
    TEST_ASSERT_EQUAL_UINT16(NMEA_SIZE_MIN, dma_size);
}

/*****************************************************************************************************/
/**
 * @brief init again while receiving starts afresh, and what came before is gone.
 */
static void test_init_again_while_receiving(void)
{
    start();
    receive("$GPHDT,12");
    TEST_ASSERT_EQUAL_UINT32(0U, nmea_read(&gps, &data));
    TEST_ASSERT_NOT_EQUAL(0U, gps.priv.length);

    start();
    TEST_ASSERT_EQUAL_UINT32(2U, aborts);
    TEST_ASSERT_EQUAL_UINT32(2U, starts);
    TEST_ASSERT_EQUAL_UINT8(0U, gps.priv.length);
    TEST_ASSERT_EQUAL_UINT16(0U, gps.priv.head);
    TEST_ASSERT_EQUAL_UINT16(0U, gps.priv.tail);

    /* The rest of the old sentence is not a sentence. */
    receive("3.4,T*00\r\n");
    TEST_ASSERT_EQUAL_UINT32(NMEA_HEADING_TRUE, take("HEHDT,274.07,T"));
    TEST_ASSERT_EQUAL_UINT16(27407U, data.heading_true);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);
    TEST_ASSERT_EQUAL_UINT32(1U, gps.data.sentences);
}

/*****************************************************************************************************/
/**
 * @brief The standard's GGA.
 */
static void test_a_gga(void)
{
    start();

    TEST_ASSERT_EQUAL_HEX32(GGA_BITS, take(GGA));
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS, data.valid);
    TEST_ASSERT_EQUAL_UINT8(12U, data.hour);
    TEST_ASSERT_EQUAL_UINT8(35U, data.minute);
    TEST_ASSERT_EQUAL_UINT8(19U, data.second);
    TEST_ASSERT_EQUAL_UINT16(0U, data.millisecond);
    TEST_ASSERT_EQUAL_INT32(481173000, data.latitude);
    TEST_ASSERT_EQUAL_INT32(115166667, data.longitude);
    TEST_ASSERT_EQUAL_UINT8(1U, data.fix);
    TEST_ASSERT_EQUAL_UINT8(8U, data.satellites);
    TEST_ASSERT_EQUAL_UINT16(90U, data.hdop);
    TEST_ASSERT_EQUAL_INT32(545400, data.altitude);
    TEST_ASSERT_EQUAL_UINT32(1U, gps.data.sentences);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);

    /* Read once only. */
    TEST_ASSERT_EQUAL_UINT32(0U, nmea_read(&gps, &data));
    TEST_ASSERT_EQUAL_UINT32(1U, gps.data.sentences);
}

/*****************************************************************************************************/
/**
 * @brief A GGA with no fix takes the position away, even one it still sends.
 */
static void test_a_gga_with_no_fix(void)
{
    start();
    (void)take(GGA);

    TEST_ASSERT_EQUAL_HEX32(GGA_BITS,
                            take("GPGGA,123520,4807.038,N,01131.000,E,0,00,,545.4,M,,M,,"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_TIME | NMEA_FIX, data.valid);
    TEST_ASSERT_EQUAL_UINT8(20U, data.second);
    TEST_ASSERT_EQUAL_UINT8(0U, data.fix);
    TEST_ASSERT_EQUAL_UINT8(0U, data.satellites);
    TEST_ASSERT_EQUAL_UINT16(0U, data.hdop);

    /* The values stay as they were. Only their bits say they are old. */
    TEST_ASSERT_EQUAL_INT32(481173000, data.latitude);
    TEST_ASSERT_EQUAL_INT32(545400, data.altitude);

    /* Nothing at all, as a receiver sends it before it knows the time. */
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS, take("GPGGA,,,,,,0,00,99.99,,,,,,"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_FIX, data.valid);
    TEST_ASSERT_EQUAL_UINT16(9999U, data.hdop);

    /* A fix without an altitude. */
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS, take("GPGGA,123521,4807.038,N,01131.000,E,2,05,1.5,,M,,M,,"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_TIME | NMEA_FIX | NMEA_POSITION, data.valid);
    TEST_ASSERT_EQUAL_UINT8(2U, data.fix);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);
}

/*****************************************************************************************************/
/**
 * @brief The standard's RMC.
 */
static void test_a_rmc(void)
{
    start();

    TEST_ASSERT_EQUAL_HEX32(RMC_BITS, take(RMC));
    TEST_ASSERT_EQUAL_HEX32(RMC_BITS, data.valid);
    TEST_ASSERT_EQUAL_UINT8(12U, data.hour);
    TEST_ASSERT_EQUAL_UINT8(23U, data.day);
    TEST_ASSERT_EQUAL_UINT8(3U, data.month);
    TEST_ASSERT_EQUAL_UINT16(1994U, data.year);
    TEST_ASSERT_EQUAL_INT32(481173000, data.latitude);
    TEST_ASSERT_EQUAL_INT32(115166667, data.longitude);

    /* 22.4 knots is 11523.6 mm/s. */
    TEST_ASSERT_EQUAL_UINT32(11524U, data.speed);
    TEST_ASSERT_EQUAL_UINT16(8440U, data.course);

    /* The most it takes: a million knots, 514444444.4 mm/s. */
    TEST_ASSERT_EQUAL_HEX32(RMC_BITS,
                            take("GPRMC,123520,A,4807.038,N,01131.000,E,1000000.000,0,230394,,"));
    TEST_ASSERT_EQUAL_UINT32(514444444U, data.speed);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);

    TEST_ASSERT_EQUAL_HEX32(RMC_BITS & ~NMEA_SPEED,
                            take("GPRMC,123520,A,4807.038,N,01131.000,E,1000000.001,0,230394,,"));
    TEST_ASSERT_EQUAL_HEX32(RMC_BITS & ~NMEA_SPEED,
                            take("GPRMC,123520,A,4807.038,N,01131.000,E,-0.001,0,230394,,"));
    TEST_ASSERT_EQUAL_UINT32(2U, gps.data.errors);
    TEST_ASSERT_EQUAL_UINT32(514444444U, data.speed);

    /* A thousandth of a knot is half a mm/s, and rounds up, as does 0.45 knots,
       231.5 mm/s. */
    TEST_ASSERT_EQUAL_HEX32(RMC_BITS, take("GPRMC,123520,A,4807.038,N,01131.000,E,0.001,0,230394,,"));
    TEST_ASSERT_EQUAL_UINT32(1U, data.speed);
    TEST_ASSERT_EQUAL_HEX32(RMC_BITS, take("GPRMC,123520,A,4807.038,N,01131.000,E,0.45,0,230394,,"));
    TEST_ASSERT_EQUAL_UINT32(232U, data.speed);
}

/*****************************************************************************************************/
/**
 * @brief An RMC that is void takes the position, speed and course away, and keeps the time.
 */
static void test_a_void_rmc(void)
{
    start();
    (void)take(RMC);

    TEST_ASSERT_EQUAL_HEX32(RMC_BITS, take("GPRMC,123521,V,4807.038,N,01131.000,E,1.0,2.0,240394,,"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_TIME | NMEA_DATE, data.valid);
    TEST_ASSERT_EQUAL_UINT8(21U, data.second);
    TEST_ASSERT_EQUAL_UINT8(24U, data.day);
    TEST_ASSERT_EQUAL_UINT32(11524U, data.speed);

    /* Standing still, a receiver may leave the course empty. */
    TEST_ASSERT_EQUAL_HEX32(RMC_BITS, take("GPRMC,123522,A,4807.038,N,01131.000,E,0.0,,240394,,"));
    TEST_ASSERT_EQUAL_HEX32(RMC_BITS & ~NMEA_COURSE, data.valid);
    TEST_ASSERT_EQUAL_UINT32(0U, data.speed);

    /* A status that is not A, empty or not, is no fix either. */
    (void)take(RMC);
    TEST_ASSERT_EQUAL_HEX32(RMC_BITS, take("GPRMC,123523,,4807.038,N,01131.000,E,1.0,2.0,240394,,"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_TIME | NMEA_DATE, data.valid);
    TEST_ASSERT_EQUAL_HEX32(RMC_BITS, take("GPRMC,123523,AV,4807.038,N,01131.000,E,1.0,2.0,240394,,"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_TIME | NMEA_DATE, data.valid);

    /* No time and no date yet. */
    TEST_ASSERT_EQUAL_HEX32(RMC_BITS, take("GPRMC,,V,,,,,,,,,,N"));
    TEST_ASSERT_EQUAL_HEX32(0U, data.valid);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);
}

/*****************************************************************************************************/
/**
 * @brief South and west are below 0.
 */
static void test_south_and_west(void)
{
    start();

    (void)take("GPGGA,000000,3351.12345,S,15112.67890,W,1,04,2.0,-12.5,M,,M,,");
    TEST_ASSERT_EQUAL_INT32(exact(-33, -5112345), data.latitude);
    TEST_ASSERT_EQUAL_INT32(-338520575, data.latitude);
    TEST_ASSERT_EQUAL_INT32(-1512113150, data.longitude);
    TEST_ASSERT_EQUAL_INT32(-12500, data.altitude);

    (void)take("GPGGA,000000,0000.00000,N,00000.00000,E,1,04,2.0,0,M,,M,,");
    TEST_ASSERT_EQUAL_INT32(0, data.latitude);
    TEST_ASSERT_EQUAL_INT32(0, data.longitude);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);
}

/*****************************************************************************************************/
/**
 * @brief Every minute of a degree, to its fifth place, as the equation gives it.
 */
static void test_every_minute(void)
{
    char    body[100];
    int32_t minutes;

    start();

    for (minutes = 0; minutes < 6000000; minutes += 997)
    {
        (void)snprintf(body, sizeof(body),
                       "GPGGA,000000,45%02ld.%05ld,N,179%02ld.%05ld,W,1,04,2.0,0,M,,M,,",
                       (long)(minutes / 100000), (long)(minutes % 100000),
                       (long)(minutes / 100000), (long)(minutes % 100000));

        TEST_ASSERT_EQUAL_HEX32(GGA_BITS, take(body));
        TEST_ASSERT_EQUAL_INT32(exact(45, minutes), data.latitude);
        TEST_ASSERT_EQUAL_INT32(-exact(179, minutes), data.longitude);
    }

    /* The last of all. */
    (void)take("GPGGA,000000,4559.99999,N,17959.99999,E,1,04,2.0,0,M,,M,,");
    TEST_ASSERT_EQUAL_INT32(459999998, data.latitude);
    TEST_ASSERT_EQUAL_INT32(exact(179, 5999999), data.longitude);

    /* Places past the fifth round it. */
    (void)take("GPGGA,000000,4500.000015,N,17900.0000149,E,1,04,2.0,0,M,,M,,");
    TEST_ASSERT_EQUAL_INT32(exact(45, 2), data.latitude);
    TEST_ASSERT_EQUAL_INT32(exact(179, 1), data.longitude);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);
}

/*****************************************************************************************************/
/**
 * @brief 90 and 180 degrees are the ends, and 60 minutes is not a minute.
 */
static void test_the_ends_of_the_range(void)
{
    start();

    TEST_ASSERT_EQUAL_HEX32(GGA_BITS,
                            take("GPGGA,000000,9000.00000,S,18000.00000,W,1,04,2.0,0,M,,M,,"));
    TEST_ASSERT_EQUAL_INT32(-900000000, data.latitude);
    TEST_ASSERT_EQUAL_INT32(-1800000000, data.longitude);

    /* Each of these is dropped, and the position stays. */
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS & ~NMEA_POSITION,
                            take("GPGGA,000000,9000.00001,N,00000.00000,E,1,04,2.0,0,M,,M,,"));
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS & ~NMEA_POSITION,
                            take("GPGGA,000000,0000.00000,N,18000.00001,E,1,04,2.0,0,M,,M,,"));
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS & ~NMEA_POSITION,
                            take("GPGGA,000000,4560.00000,N,00000.00000,E,1,04,2.0,0,M,,M,,"));
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS & ~NMEA_POSITION,
                            take("GPGGA,000000,0000.00000,N,17960.00000,E,1,04,2.0,0,M,,M,,"));
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS & ~NMEA_POSITION,
                            take("GPGGA,000000,-0000.00001,N,00000.00000,E,1,04,2.0,0,M,,M,,"));
    TEST_ASSERT_EQUAL_UINT32(5U, gps.data.errors);
    TEST_ASSERT_EQUAL_INT32(-900000000, data.latitude);
    TEST_ASSERT_EQUAL_INT32(-1800000000, data.longitude);
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS, data.valid);

    /* The hemispheres are N, S, E and W, and nothing else. */
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS & ~NMEA_POSITION,
                            take("GPGGA,000000,0100.00000,X,00100.00000,E,1,04,2.0,0,M,,M,,"));
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS & ~NMEA_POSITION,
                            take("GPGGA,000000,0100.00000,N,00100.00000,N,1,04,2.0,0,M,,M,,"));
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS & ~NMEA_POSITION,
                            take("GPGGA,000000,0100.00000,,00100.00000,E,1,04,2.0,0,M,,M,,"));
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS & ~NMEA_POSITION,
                            take("GPGGA,000000,0100.00000,N,,E,1,04,2.0,0,M,,M,,"));
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS & ~NMEA_POSITION,
                            take("GPGGA,000000,,N,00100.00000,E,1,04,2.0,0,M,,M,,"));
    TEST_ASSERT_EQUAL_UINT32(10U, gps.data.errors);
    TEST_ASSERT_EQUAL_INT32(-900000000, data.latitude);

    /* N and E as they are. */
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS, take("GPGGA,000000,0100.00000,N,00100.00000,E,1,04,2.0,0,M,,M,,"));
    TEST_ASSERT_EQUAL_INT32(10000000, data.latitude);
    TEST_ASSERT_EQUAL_INT32(10000000, data.longitude);
}

/*****************************************************************************************************/
/**
 * @brief The headings, the depth and the water temperature.
 */
static void test_compass_and_sounder(void)
{
    start();

    TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_TRUE, take("HEHDT,274.07,T"));
    TEST_ASSERT_EQUAL_UINT16(27407U, data.heading_true);
    TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_MAGNETIC, take("HCHDM,360.00,M"));
    TEST_ASSERT_EQUAL_UINT16(36000U, data.heading_magnetic);
    TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_TRUE | NMEA_HEADING_MAGNETIC, data.valid);

    TEST_ASSERT_EQUAL_HEX32(NMEA_DEPTH, take("SDDPT,12.3,-1.25"));
    TEST_ASSERT_EQUAL_UINT32(12300U, data.depth);
    TEST_ASSERT_EQUAL_INT32(-1250, data.depth_offset);

    /* No offset set, and NMEA 3.0's range after it. */
    TEST_ASSERT_EQUAL_HEX32(NMEA_DEPTH, take("SDDPT,4.5,,100"));
    TEST_ASSERT_EQUAL_UINT32(4500U, data.depth);
    TEST_ASSERT_EQUAL_INT32(0, data.depth_offset);
    TEST_ASSERT_EQUAL_HEX32(NMEA_DEPTH, take("SDDPT,0.5,0.3"));
    TEST_ASSERT_EQUAL_INT32(300, data.depth_offset);

    TEST_ASSERT_EQUAL_HEX32(NMEA_WATER_TEMPERATURE, take("YXMTW,-1.5,C"));
    TEST_ASSERT_EQUAL_INT16(-150, data.water_temperature);
    TEST_ASSERT_EQUAL_HEX32(NMEA_WATER_TEMPERATURE, take("YXMTW,327.67,C"));
    TEST_ASSERT_EQUAL_INT16(32767, data.water_temperature);
    TEST_ASSERT_EQUAL_HEX32(NMEA_WATER_TEMPERATURE, take("YXMTW,-327.68,C"));
    TEST_ASSERT_EQUAL_INT16(-32768, data.water_temperature);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);

    /* Out of range, or not a number: dropped, and the value stays. */
    TEST_ASSERT_EQUAL_HEX32(0U, take("HEHDT,360.01,T"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("HCHDM,-0.01,M"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("SDDPT,-0.001,0"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("SDDPT,1.0,x"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("YXMTW,327.68,C"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("YXMTW,-327.69,C"));
    TEST_ASSERT_EQUAL_UINT32(6U, gps.data.errors);
    TEST_ASSERT_EQUAL_UINT16(27407U, data.heading_true);
    TEST_ASSERT_EQUAL_UINT16(36000U, data.heading_magnetic);
    TEST_ASSERT_EQUAL_UINT32(500U, data.depth);
    TEST_ASSERT_EQUAL_INT32(300, data.depth_offset);
    TEST_ASSERT_EQUAL_INT16(-32768, data.water_temperature);

    /* Empty: the sounder has lost the bottom. */
    TEST_ASSERT_EQUAL_HEX32(NMEA_DEPTH, take("SDDPT,,0.3"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_TRUE | NMEA_HEADING_MAGNETIC | NMEA_WATER_TEMPERATURE,
                            data.valid);
    TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_TRUE, take("HEHDT,,T"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_WATER_TEMPERATURE, take("YXMTW,,C"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_MAGNETIC, take("HCHDM,,M"));
    TEST_ASSERT_EQUAL_HEX32(0U, data.valid);
    TEST_ASSERT_EQUAL_UINT32(6U, gps.data.errors);
}

/*****************************************************************************************************/
/**
 * @brief A checksum that does not match drops the sentence whole.
 */
static void test_the_checksum(void)
{
    char    text[100];
    uint8_t sum = checksum("HEHDT,123.45,T");
    char    last;

    start();

    (void)snprintf(text, sizeof(text), "$HEHDT,123.45,T*%02X\r\n", (uint8_t)(sum ^ 0x01U));
    receive(text);
    (void)snprintf(text, sizeof(text), "$HEHDT,123.45,T*%02X\r\n", (uint8_t)(sum ^ 0x10U));
    receive(text);
    TEST_ASSERT_EQUAL_HEX32(0U, nmea_read(&gps, &data));
    TEST_ASSERT_EQUAL_UINT32(2U, gps.data.errors);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.sentences);
    TEST_ASSERT_EQUAL_HEX32(0U, data.valid);

    /* No checksum, or half of one. */
    receive("$HEHDT,123.45,T\r\n");
    (void)snprintf(text, sizeof(text), "$HEHDT,123.45,T*%X\r\n", sum >> 4);
    receive(text);
    receive("$HDT*\r\n");
    TEST_ASSERT_EQUAL_HEX32(0U, nmea_read(&gps, &data));
    TEST_ASSERT_EQUAL_UINT32(5U, gps.data.errors);

    /* The right digits, but no * before them. */
    (void)snprintf(text, sizeof(text), "$HEHDT,123.45,T,%02X\r\n", sum);
    receive(text);
    TEST_ASSERT_EQUAL_HEX32(0U, nmea_read(&gps, &data));
    TEST_ASSERT_EQUAL_UINT32(6U, gps.data.errors);

    /* Lower case is a hex digit too. */
    (void)snprintf(text, sizeof(text), "$HEHDT,123.45,T*%02x\r\n", sum);
    receive(text);
    TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_TRUE, nmea_read(&gps, &data));
    TEST_ASSERT_EQUAL_UINT16(12345U, data.heading_true);

    /* A last digit that is not one, with a first one that would make the sum
       match if it were read as 16: a sentence whose sum is a multiple of 16. */
    for (last = '0'; last <= 'Z'; last++)
    {
        (void)snprintf(text, sizeof(text), "GPTXT,01,01,01,%c", last);
        sum = checksum(text);

        if (((sum % 16U) == 0U) && (sum != 0U))
        {
            break;
        }
    }

    TEST_ASSERT_EQUAL_UINT8(0U, sum % 16U);
    TEST_ASSERT_NOT_EQUAL(0U, sum);
    (void)snprintf(text, sizeof(text), "$GPTXT,01,01,01,%c*%XG\r\n", last, (sum / 16U) - 1U);
    receive(text);
    (void)snprintf(text, sizeof(text), "$GPTXT,01,01,01,%c*G%X\r\n", last, sum % 16U);
    receive(text);
    (void)snprintf(text, sizeof(text), "$GPTXT,01,01,01,%c*%Xg\r\n", last, (sum / 16U) - 1U);
    receive(text);
    TEST_ASSERT_EQUAL_HEX32(0U, nmea_read(&gps, &data));
    TEST_ASSERT_EQUAL_UINT32(9U, gps.data.errors);

    /* The character after 9 is not 10: a sum that ends in A, sent with a :. */
    for (last = '0'; last <= 'Z'; last++)
    {
        (void)snprintf(text, sizeof(text), "GPTXT,01,01,02,%c", last);
        sum = checksum(text);

        if ((sum % 16U) == 10U)
        {
            break;
        }
    }

    TEST_ASSERT_EQUAL_UINT8(10U, sum % 16U);
    (void)snprintf(text, sizeof(text), "$GPTXT,01,01,02,%c*%X:\r\n", last, sum / 16U);
    receive(text);
    TEST_ASSERT_EQUAL_HEX32(0U, nmea_read(&gps, &data));
    TEST_ASSERT_EQUAL_UINT32(10U, gps.data.errors);
    TEST_ASSERT_EQUAL_UINT32(1U, gps.data.sentences);
}

/*****************************************************************************************************/
/**
 * @brief What is not a sentence is passed by, and sentences nmea does not read are only counted.
 */
static void test_what_is_not_read(void)
{
    start();

    receive("garbage\r\n!AIVDM,1,1,,A,13aG?P,0*7B\r\n\r\n");
    TEST_ASSERT_EQUAL_HEX32(0U, nmea_read(&gps, &data));
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.sentences);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);

    TEST_ASSERT_EQUAL_HEX32(0U, take("YXXDR,C,21.5,C,AIRTEMP"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("GPTXT,01,01,02,ANTSTATUS=OK"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("PGRME,15.0,M,45.0,M,25.0,M"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("PUBX,00,123519,4807.038,N"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("GPGGAX,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,,M,,"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("GGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,,M,,"));
    TEST_ASSERT_EQUAL_UINT32(6U, gps.data.sentences);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);
    TEST_ASSERT_EQUAL_HEX32(0U, data.valid);

    /* An address alone, nine characters with $ and the checksum, is a
       sentence. One letter less is not. */
    TEST_ASSERT_EQUAL_HEX32(0U, take("GPXDR"));
    TEST_ASSERT_EQUAL_UINT32(7U, gps.data.sentences);
    TEST_ASSERT_EQUAL_HEX32(0U, take("GPXD"));
    TEST_ASSERT_EQUAL_UINT32(7U, gps.data.sentences);
    TEST_ASSERT_EQUAL_UINT32(1U, gps.data.errors);

    /* The whole name counts. */
    TEST_ASSERT_EQUAL_HEX32(0U, take("GPGGX,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,,M,,"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("GPRMX,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,,"));
    TEST_ASSERT_EQUAL_HEX32(0U, data.valid);

    /* Any talker. */
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS, take("GNGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,,M,,"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_TRUE, take("GPHDT,1.0,T"));

    /* Fields a sentence does not send read as empty. HEHDT's checksum is 55,
       which would read as a heading if they did not. */
    TEST_ASSERT_EQUAL_UINT8(0x55U, checksum("HEHDT"));
    TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_TRUE, take("HEHDT"));
    TEST_ASSERT_EQUAL_HEX32(0U, data.valid & NMEA_HEADING_TRUE);
    TEST_ASSERT_EQUAL_UINT16(100U, data.heading_true);
    TEST_ASSERT_EQUAL_UINT32(1U, gps.data.errors);
}

/*****************************************************************************************************/
/**
 * @brief A sentence cut short, or one far too long, is dropped, and the next one is read.
 */
static void test_cut_and_too_long(void)
{
    char    body[NMEA_LINE_MAX + 2U];
    uint8_t length;

    start();

    receive("$GPGGA,123519,48");
    TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_TRUE, take("GPHDT,1.0,T"));
    TEST_ASSERT_EQUAL_UINT32(1U, gps.data.errors);
    TEST_ASSERT_EQUAL_UINT32(1U, gps.data.sentences);

    /* The longest that is read: $, the body and *HH, NMEA_LINE_MAX in all. */
    memset(body, 0, sizeof(body));
    memcpy(body, "GPTXT,", 6U);
    memset(&body[6], 'A', NMEA_LINE_MAX - 4U - 6U);
    TEST_ASSERT_EQUAL_HEX32(0U, take(body));
    TEST_ASSERT_EQUAL_UINT32(2U, gps.data.sentences);
    TEST_ASSERT_EQUAL_UINT32(1U, gps.data.errors);

    /* One more is too long. */
    length = (uint8_t)strlen(body);
    body[length] = 'A';
    TEST_ASSERT_EQUAL_HEX32(0U, take(body));
    TEST_ASSERT_EQUAL_UINT32(2U, gps.data.sentences);
    TEST_ASSERT_EQUAL_UINT32(2U, gps.data.errors);
    TEST_ASSERT_EQUAL_UINT8(0U, gps.priv.length);

    TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_TRUE, take("GPHDT,2.0,T"));
    TEST_ASSERT_EQUAL_UINT16(200U, data.heading_true);
    TEST_ASSERT_EQUAL_UINT32(2U, gps.data.errors);
}

/*****************************************************************************************************/
/**
 * @brief CR or LF alone ends a sentence, and a line end with nothing before it is nothing.
 */
static void test_line_ends(void)
{
    char text[60];

    start();

    (void)snprintf(text, sizeof(text), "$GPHDT,1.0,T*%02X\r", checksum("GPHDT,1.0,T"));
    receive(text);
    (void)snprintf(text, sizeof(text), "$GPHDT,2.0,T*%02X\n", checksum("GPHDT,2.0,T"));
    receive(text);
    (void)snprintf(text, sizeof(text), "$GPHDM,3.0,M*%02X\n\r\n\r", checksum("GPHDM,3.0,M"));
    receive(text);

    TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_TRUE | NMEA_HEADING_MAGNETIC, nmea_read(&gps, &data));
    TEST_ASSERT_EQUAL_UINT32(3U, gps.data.sentences);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);
    TEST_ASSERT_EQUAL_UINT16(200U, data.heading_true);
    TEST_ASSERT_EQUAL_UINT16(300U, data.heading_magnetic);
}

/*****************************************************************************************************/
/**
 * @brief Times and dates, at their ends.
 */
static void test_times_and_dates(void)
{
    start();

    (void)take("GPRMC,123519.25,V,,,,,,,010180,,");
    TEST_ASSERT_EQUAL_UINT8(19U, data.second);
    TEST_ASSERT_EQUAL_UINT16(250U, data.millisecond);
    TEST_ASSERT_EQUAL_UINT8(1U, data.day);
    TEST_ASSERT_EQUAL_UINT8(1U, data.month);
    TEST_ASSERT_EQUAL_UINT16(1980U, data.year);

    (void)take("GPRMC,235960.999,V,,,,,,,311279,,");
    TEST_ASSERT_EQUAL_UINT8(23U, data.hour);
    TEST_ASSERT_EQUAL_UINT8(59U, data.minute);
    TEST_ASSERT_EQUAL_UINT8(60U, data.second);
    TEST_ASSERT_EQUAL_UINT16(999U, data.millisecond);
    TEST_ASSERT_EQUAL_UINT8(31U, data.day);
    TEST_ASSERT_EQUAL_UINT8(12U, data.month);
    TEST_ASSERT_EQUAL_UINT16(2079U, data.year);
    TEST_ASSERT_EQUAL_HEX32(NMEA_TIME | NMEA_DATE, data.valid);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);

    (void)take("GPRMC,000000,V,,,,,,,150626,,");
    TEST_ASSERT_EQUAL_UINT8(0U, data.hour);
    TEST_ASSERT_EQUAL_UINT8(0U, data.minute);
    TEST_ASSERT_EQUAL_UINT8(0U, data.second);
    TEST_ASSERT_EQUAL_UINT16(2026U, data.year);

    /* None of these is a time, and none of these a date. */
    TEST_ASSERT_EQUAL_HEX32(RMC_BITS & ~NMEA_TIME, take("GPRMC,240000,V,,,,,,,150626,,"));
    TEST_ASSERT_EQUAL_HEX32(RMC_BITS & ~NMEA_TIME, take("GPRMC,126000,V,,,,,,,150626,,"));
    TEST_ASSERT_EQUAL_HEX32(RMC_BITS & ~NMEA_TIME, take("GPRMC,125961,V,,,,,,,150626,,"));
    TEST_ASSERT_EQUAL_HEX32(RMC_BITS & ~NMEA_DATE, take("GPRMC,000000,V,,,,,,,000626,,"));
    TEST_ASSERT_EQUAL_HEX32(RMC_BITS & ~NMEA_DATE, take("GPRMC,000000,V,,,,,,,150026,,"));
    TEST_ASSERT_EQUAL_HEX32(RMC_BITS & ~NMEA_DATE, take("GPRMC,000000,V,,,,,,,151326,,"));
    TEST_ASSERT_EQUAL_HEX32(RMC_BITS & ~NMEA_DATE, take("GPRMC,000000,V,,,,,,,321226,,"));
    TEST_ASSERT_EQUAL_HEX32(RMC_BITS & ~NMEA_DATE, take("GPRMC,000000,V,,,,,,,-10126,,"));
    TEST_ASSERT_EQUAL_UINT32(8U, gps.data.errors);
    TEST_ASSERT_EQUAL_HEX32(NMEA_TIME | NMEA_DATE, data.valid);
    TEST_ASSERT_EQUAL_UINT8(15U, data.day);
    TEST_ASSERT_EQUAL_UINT8(6U, data.month);
}

/*****************************************************************************************************/
/**
 * @brief Numbers are rounded to the places kept, and what is not a number is dropped.
 */
static void test_numbers(void)
{
    start();

    TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_TRUE, take("HEHDT,84.445,T"));
    TEST_ASSERT_EQUAL_UINT16(8445U, data.heading_true);
    TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_TRUE, take("HEHDT,84.4449,T"));
    TEST_ASSERT_EQUAL_UINT16(8444U, data.heading_true);
    TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_TRUE, take("HEHDT,1.,T"));
    TEST_ASSERT_EQUAL_UINT16(100U, data.heading_true);
    TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_TRUE, take("HEHDT,.5,T"));
    TEST_ASSERT_EQUAL_UINT16(50U, data.heading_true);
    TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_TRUE, take("HEHDT,7,T"));
    TEST_ASSERT_EQUAL_UINT16(700U, data.heading_true);
    TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_TRUE, take("HEHDT,000359.990,T"));
    TEST_ASSERT_EQUAL_UINT16(35999U, data.heading_true);
    TEST_ASSERT_EQUAL_HEX32(NMEA_WATER_TEMPERATURE, take("YXMTW,-12.345,C"));
    TEST_ASSERT_EQUAL_INT16(-1235, data.water_temperature);
    TEST_ASSERT_EQUAL_HEX32(NMEA_WATER_TEMPERATURE, take("YXMTW,-0.004,C"));
    TEST_ASSERT_EQUAL_INT16(0, data.water_temperature);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);

    /* The biggest an int32_t is read to: 2147483639 mm, and one more is too big. */
    (void)take("GPGGA,000000,,,,,1,04,2.0,2147483.639,M,,M,,");
    TEST_ASSERT_EQUAL_INT32(2147483639, data.altitude);
    (void)take("GPGGA,000000,,,,,1,04,2.0,-2147483.639,M,,M,,");
    TEST_ASSERT_EQUAL_INT32(-2147483639, data.altitude);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);

    TEST_ASSERT_EQUAL_HEX32(GGA_BITS & ~NMEA_ALTITUDE, take("GPGGA,000000,,,,,1,04,2.0,2147483.64,M,,M,,"));
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS & ~NMEA_ALTITUDE, take("GPGGA,000000,,,,,1,04,2.0,2147484,M,,M,,"));
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS & ~NMEA_ALTITUDE, take("GPGGA,000000,,,,,1,04,2.0,99999999999,M,,M,,"));
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS & ~NMEA_ALTITUDE, take("GPGGA,000000,,,,,1,04,2.0,2147483.648,M,,M,,"));
    TEST_ASSERT_EQUAL_UINT32(4U, gps.data.errors);
    TEST_ASSERT_EQUAL_INT32(-2147483639, data.altitude);

    /* Not numbers. */
    TEST_ASSERT_EQUAL_HEX32(0U, take("HEHDT,-,T"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("HEHDT,.,T"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("HEHDT,1.2.3,T"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("HEHDT,--1,T"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("HEHDT,1e2,T"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("HEHDT,+1,T"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("HEHDT, 1,T"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("HEHDT,1:,T"));
    TEST_ASSERT_EQUAL_HEX32(0U, take("HEHDT,1/,T"));
    TEST_ASSERT_EQUAL_UINT32(13U, gps.data.errors);
    TEST_ASSERT_EQUAL_UINT16(35999U, data.heading_true);

    /* With no places kept, a point and a digit still make a number. */
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS, take("GPGGA,000000,,,,,1,.5,2.0,,M,,M,,"));
    TEST_ASSERT_EQUAL_UINT8(1U, data.satellites);
    TEST_ASSERT_EQUAL_UINT32(13U, gps.data.errors);
}

/*****************************************************************************************************/
/**
 * @brief A field that does not read drops that value, and the rest of the sentence is read.
 */
static void test_a_field_that_does_not_read(void)
{
    start();

    TEST_ASSERT_EQUAL_HEX32(GGA_BITS & ~NMEA_ALTITUDE,
                            take("GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,54x.4,M,46.9,M,,"));
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS & ~NMEA_ALTITUDE, data.valid);
    TEST_ASSERT_EQUAL_INT32(481173000, data.latitude);
    TEST_ASSERT_EQUAL_UINT8(8U, data.satellites);
    TEST_ASSERT_EQUAL_UINT32(1U, gps.data.errors);

    /* The fix, the satellites and the hdop come and go together. */
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS & ~NMEA_FIX,
                            take("GPGGA,123520,4807.038,N,01131.000,E,9,09,1.0,545.4,M,,M,,"));
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS & ~NMEA_FIX,
                            take("GPGGA,123520,4807.038,N,01131.000,E,,09,1.0,545.4,M,,M,,"));
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS & ~NMEA_FIX,
                            take("GPGGA,123520,4807.038,N,01131.000,E,2,256,1.0,545.4,M,,M,,"));
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS & ~NMEA_FIX,
                            take("GPGGA,123520,4807.038,N,01131.000,E,2,-1,1.0,545.4,M,,M,,"));
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS & ~NMEA_FIX,
                            take("GPGGA,123520,4807.038,N,01131.000,E,2,09,655.36,545.4,M,,M,,"));
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS & ~NMEA_FIX,
                            take("GPGGA,123520,4807.038,N,01131.000,E,2,09,-0.01,545.4,M,,M,,"));
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS & ~NMEA_FIX,
                            take("GPGGA,123520,4807.038,N,01131.000,E,-1,09,1.0,545.4,M,,M,,"));
    TEST_ASSERT_EQUAL_UINT32(8U, gps.data.errors);
    TEST_ASSERT_EQUAL_UINT8(1U, data.fix);
    TEST_ASSERT_EQUAL_UINT8(8U, data.satellites);
    TEST_ASSERT_EQUAL_UINT16(90U, data.hdop);

    /* The ends of each. */
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS,
                            take("GPGGA,123520,4807.038,N,01131.000,E,8,255,655.35,545.4,M,,M,,"));
    TEST_ASSERT_EQUAL_UINT8(8U, data.fix);
    TEST_ASSERT_EQUAL_UINT8(255U, data.satellites);
    TEST_ASSERT_EQUAL_UINT16(65535U, data.hdop);
    TEST_ASSERT_EQUAL_UINT32(8U, gps.data.errors);

    /* A fix that does not read still lets the position through. */
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS & ~NMEA_FIX,
                            take("GPGGA,123521,0100.00000,N,00100.00000,E,x,09,1.0,1,M,,M,,"));
    TEST_ASSERT_EQUAL_INT32(10000000, data.latitude);
    TEST_ASSERT_EQUAL_INT32(1000, data.altitude);
}

/*****************************************************************************************************/
/**
 * @brief Sentences that run past the end of memory go on from its start.
 */
static void test_memory_wraps(void)
{
    uint32_t i;

    start();

    for (i = 0U; i < 20U; i++)
    {
        TEST_ASSERT_EQUAL_HEX32(GGA_BITS, take(GGA));
        TEST_ASSERT_EQUAL_HEX32(RMC_BITS, take(RMC));
        TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_TRUE, take("HEHDT,274.07,T"));
    }

    TEST_ASSERT_EQUAL_UINT32(60U, gps.data.sentences);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);
    TEST_ASSERT_EQUAL_INT32(481173000, data.latitude);
    TEST_ASSERT_EQUAL_UINT32(0U, lost);

    /* Bytes that stop exactly at the end, and at half way. */
    start();
    receive("$GPHDT,1.0,T*");
    TEST_ASSERT_EQUAL_HEX32(0U, nmea_read(&gps, &data));
    while (dma_at != 0U)
    {
        receive_byte((uint8_t)'\n');
    }
    TEST_ASSERT_EQUAL_UINT16(0U, gps.priv.head);
    TEST_ASSERT_EQUAL_HEX32(0U, nmea_read(&gps, &data));
    TEST_ASSERT_EQUAL_UINT16(0U, gps.priv.tail);
    TEST_ASSERT_EQUAL_UINT32(1U, gps.data.errors);

    while (dma_at != (sizeof(memory) / 2U))
    {
        receive_byte((uint8_t)'\n');
    }
    TEST_ASSERT_EQUAL_UINT16(sizeof(memory) / 2U, gps.priv.head);
    TEST_ASSERT_EQUAL_HEX32(0U, nmea_read(&gps, &data));
    TEST_ASSERT_EQUAL_UINT16(sizeof(memory) / 2U, gps.priv.tail);
    TEST_ASSERT_EQUAL_HEX32(GGA_BITS, take(GGA));
}

/*****************************************************************************************************/
/**
 * @brief A sentence may come in pieces, and several may come before a read.
 */
static void test_pieces_and_a_late_read(void)
{
    char text[100];

    start();

    (void)snprintf(text, sizeof(text), "$HEHDT,274.07,T*%02X\r\n", checksum("HEHDT,274.07,T"));
    receive("$HEH");
    TEST_ASSERT_EQUAL_HEX32(0U, nmea_read(&gps, &data));
    receive("DT,274.0");
    TEST_ASSERT_EQUAL_HEX32(0U, nmea_read(&gps, &data));
    receive(&text[12]);
    TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_TRUE, nmea_read(&gps, &data));
    TEST_ASSERT_EQUAL_UINT16(27407U, data.heading_true);

    /* Three before nmea_read() looks. The interrupt only says how far the
       DMA got, and reads none of them. */
    send("HCHDM,1.0,M");
    send("SDDPT,2.0,");
    send("YXMTW,3.0,C");
    TEST_ASSERT_EQUAL_UINT32(1U, gps.data.sentences);
    TEST_ASSERT_EQUAL_UINT16(0U, gps.data.heading_magnetic);
    TEST_ASSERT_EQUAL_UINT8(0U, gps.priv.length);
    TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_MAGNETIC | NMEA_DEPTH | NMEA_WATER_TEMPERATURE,
                            nmea_read(&gps, &data));
    TEST_ASSERT_EQUAL_UINT32(4U, gps.data.sentences);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);

    /* The copy is the handle's values, and the next read without a sentence
       says nothing came. */
    TEST_ASSERT_EQUAL_MEMORY(&gps.data, &data, sizeof(data));
    TEST_ASSERT_EQUAL_UINT16(100U, data.heading_magnetic);
    TEST_ASSERT_EQUAL_UINT32(2000U, data.depth);
    TEST_ASSERT_EQUAL_INT16(300, data.water_temperature);
    memset(&data, 0, sizeof(data));
    TEST_ASSERT_EQUAL_HEX32(0U, nmea_read(&gps, &data));
    TEST_ASSERT_EQUAL_UINT16(100U, data.heading_magnetic);
}

/*****************************************************************************************************/
/**
 * @brief An error on the line stops the reception, and nmea_read() starts it again.
 */
static void test_an_error_on_the_line(void)
{
    char text[100];

    start();

    (void)snprintf(text, sizeof(text), "$HEHDT,274.07,T*%02X\r\n", checksum("HEHDT,274.07,T"));
    receive("$HEHDT,27");
    TEST_ASSERT_EQUAL_HEX32(0U, nmea_read(&gps, &data));

    /* Noise: the HAL stops, and what comes meanwhile is lost. */
    huart.RxState = HAL_UART_STATE_READY;
    receive("XYZ");
    TEST_ASSERT_EQUAL_UINT32(3U, lost);

    /* Started again, at the start of memory. Nothing was lost of the sentence,
       so it goes on. */
    TEST_ASSERT_EQUAL_HEX32(0U, nmea_read(&gps, &data));
    TEST_ASSERT_EQUAL_UINT32(2U, starts);
    TEST_ASSERT_EQUAL_UINT32(HAL_UART_STATE_BUSY_RX, huart.RxState);
    TEST_ASSERT_EQUAL_UINT16(0U, gps.priv.head);
    TEST_ASSERT_EQUAL_UINT16(0U, gps.priv.tail);
    TEST_ASSERT_EQUAL_UINT16(0U, gps.priv.start);
    TEST_ASSERT_EQUAL_PTR(memory, dma_memory);
    TEST_ASSERT_EQUAL_UINT16(sizeof(memory), dma_size);
    receive(&text[9]);
    TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_TRUE, nmea_read(&gps, &data));
    TEST_ASSERT_EQUAL_UINT16(27407U, data.heading_true);

    /* Bytes the DMA took before it stopped are read first. */
    receive("$HEHDT,1");
    huart.RxState = HAL_UART_STATE_READY;
    TEST_ASSERT_EQUAL_HEX32(0U, nmea_read(&gps, &data));
    TEST_ASSERT_EQUAL_UINT32(3U, starts);
    receive(".0,T*XX\r\n");
    TEST_ASSERT_EQUAL_HEX32(0U, nmea_read(&gps, &data));
    TEST_ASSERT_EQUAL_UINT32(1U, gps.data.errors);

    /* The HAL refuses to start again: the next call tries again. */
    huart.RxState = HAL_UART_STATE_READY;
    start_answer  = HAL_BUSY;
    TEST_ASSERT_EQUAL_HEX32(0U, nmea_read(&gps, &data));
    TEST_ASSERT_EQUAL_UINT32(4U, starts);
    TEST_ASSERT_EQUAL_HEX32(0U, nmea_read(&gps, &data));
    TEST_ASSERT_EQUAL_UINT32(5U, starts);
    start_answer = HAL_OK;
    TEST_ASSERT_EQUAL_HEX32(0U, nmea_read(&gps, &data));
    TEST_ASSERT_EQUAL_UINT32(6U, starts);
    TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_TRUE, take("HEHDT,2.0,T"));
    TEST_ASSERT_EQUAL_UINT32(6U, starts);
}

/*****************************************************************************************************/
/**
 * @brief With a DMA that is not circular, every idle line and the end of memory stop it, and
 *        nmea_irq() starts it again where it stopped.
 */
static void test_a_dma_that_is_not_circular(void)
{
    uint32_t i;

    circular = false;
    start();

    for (i = 0U; i < 10U; i++)
    {
        TEST_ASSERT_EQUAL_HEX32(GGA_BITS, take(GGA));
        TEST_ASSERT_EQUAL_HEX32(RMC_BITS, take(RMC));
    }

    TEST_ASSERT_TRUE(starts > 21U);
    TEST_ASSERT_EQUAL_UINT32(HAL_UART_STATE_BUSY_RX, huart.RxState);
    TEST_ASSERT_EQUAL_UINT32(20U, gps.data.sentences);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);
    TEST_ASSERT_EQUAL_UINT32(0U, lost);

    /* Four, each after an idle line, before nmea_read() looks. */
    send("HCHDM,1.0,M");
    send("SDDPT,2.0,");
    send("YXMTW,3.0,C");
    send("HEHDT,4.0,T");
    TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_MAGNETIC | NMEA_DEPTH | NMEA_WATER_TEMPERATURE |
                            NMEA_HEADING_TRUE, nmea_read(&gps, &data));
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);

    /* The HAL refuses to go on: what came is read, and nmea_read() starts it
       again at the start of memory. */
    start();
    start_answer = HAL_BUSY;
    send("HEHDT,5.0,T");
    TEST_ASSERT_EQUAL_UINT32(HAL_UART_STATE_READY, huart.RxState);
    TEST_ASSERT_EQUAL_UINT16(17U, gps.priv.start);
    start_answer = HAL_OK;
    TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_TRUE, nmea_read(&gps, &data));
    TEST_ASSERT_EQUAL_UINT16(500U, data.heading_true);
    TEST_ASSERT_EQUAL_UINT32(HAL_UART_STATE_BUSY_RX, huart.RxState);
    TEST_ASSERT_EQUAL_UINT16(0U, gps.priv.start);
    TEST_ASSERT_EQUAL_PTR(memory, dma_memory);
    TEST_ASSERT_EQUAL_UINT16(sizeof(memory), dma_size);
    TEST_ASSERT_EQUAL_HEX32(NMEA_HEADING_TRUE, take("HEHDT,6.0,T"));
    TEST_ASSERT_EQUAL_PTR(&memory[17], dma_memory);
    TEST_ASSERT_EQUAL_UINT16(sizeof(memory) - 17U, dma_size);
    TEST_ASSERT_EQUAL_UINT32(0U, gps.data.errors);
    TEST_ASSERT_EQUAL_UINT32(0U, lost);
}

/*****************************************************************************************************/
/**
 * @brief Every NULL pointer is stopped by assert_param, and changes nothing.
 */
static void test_null_pointers_are_caught_by_assert(void)
{
    volatile int call;

    start();
    assert_expected = true;

    for (call = 0; call < NULL_CALLS; call++)
    {
        if (setjmp(assert_jump) == 0)
        {
            switch (call)
            {
                case 0: (void)nmea_init(NULL, &huart, memory, sizeof(memory)); break;
                case 1: (void)nmea_init(&gps, NULL, memory, sizeof(memory)); break;
                case 2: (void)nmea_init(&gps, &huart, NULL, sizeof(memory)); break;
                case 3: (void)nmea_read(NULL, &data); break;
                case 4: (void)nmea_read(&gps, NULL); break;
                default: nmea_irq(NULL, 1U); break;
            }

            TEST_FAIL_MESSAGE("a NULL went through");
        }
    }

    TEST_ASSERT_EQUAL_UINT32(NULL_CALLS, asserts);
    TEST_ASSERT_EQUAL_PTR(&huart, gps.priv.huart);
    TEST_ASSERT_EQUAL_UINT32(1U, starts);
}

/*
 * ****************************************************************************************************
 * Main
 * ****************************************************************************************************
*/

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_init_starts_the_dma);
    RUN_TEST(test_init_refuses_what_cannot_work);
    RUN_TEST(test_init_again_while_receiving);
    RUN_TEST(test_a_gga);
    RUN_TEST(test_a_gga_with_no_fix);
    RUN_TEST(test_a_rmc);
    RUN_TEST(test_a_void_rmc);
    RUN_TEST(test_south_and_west);
    RUN_TEST(test_every_minute);
    RUN_TEST(test_the_ends_of_the_range);
    RUN_TEST(test_compass_and_sounder);
    RUN_TEST(test_the_checksum);
    RUN_TEST(test_what_is_not_read);
    RUN_TEST(test_cut_and_too_long);
    RUN_TEST(test_line_ends);
    RUN_TEST(test_times_and_dates);
    RUN_TEST(test_numbers);
    RUN_TEST(test_a_field_that_does_not_read);
    RUN_TEST(test_memory_wraps);
    RUN_TEST(test_pieces_and_a_late_read);
    RUN_TEST(test_an_error_on_the_line);
    RUN_TEST(test_a_dma_that_is_not_circular);
    RUN_TEST(test_null_pointers_are_caught_by_assert);
    return UNITY_END();
}
