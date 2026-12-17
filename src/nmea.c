/**
 * @file        nmea.c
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

/*
 * ****************************************************************************************************
 * Includes
 * ****************************************************************************************************
*/

#include "nmea.h"
#include <string.h>

/*
 * ****************************************************************************************************
 * Macros
 * ****************************************************************************************************
*/

/* The fields read from a sentence: its address, then the most any sentence
   here needs, nine. */
#define NMEA_FIELDS             10U

/* The shortest sentence: $, an address of five letters, * and two digits. */
#define NMEA_SHORTEST           9U

/* Above this, ten times a number and one more digit would not fit an int32_t. */
#define NMEA_NUMBER_MAX         ((INT32_MAX - 9) / 10)

/* A time as hhmmss.sss in thousandths, and a date as ddmmyy. */
#define NMEA_TIME_MAX           235960999
#define NMEA_DATE_MAX           311299

/* ddmm.mmmmm in hundred thousandths of a minute: a degree is 10^7 of them, as it
   is in the 1e-7 degrees kept, and 60 minutes 6 * 10^6. */
#define NMEA_DEGREE             10000000
#define NMEA_MINUTES            6000000

/* A knot is 1852 m an hour, so a thousandth of one is 463/900 mm/s. Up to 4000
   knots, so the product fits. */
#define NMEA_KNOT_TIMES         463U
#define NMEA_KNOT_PARTS         900U
#define NMEA_KNOTS_MAX          4000000

/* Hundredths of a degree in a circle. */
#define NMEA_CIRCLE             36000

/*
 * ****************************************************************************************************
 * Types
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief What a field holds.
 */
typedef enum
{
    NMEA_FIELD_EMPTY = 0, /**< Nothing: the sender has no value.  */
    NMEA_FIELD_GOOD  = 1, /**< A value that reads, in its range.  */
    NMEA_FIELD_BAD   = 2, /**< Text that does not read as one.    */

} nmea_field_t;

/*
 * ****************************************************************************************************
 * Private function prototypes
 * ****************************************************************************************************
*/

static void         nmea_char(nmea_t *handle, char c);
static void         nmea_sentence(nmea_t *handle);
static void         nmea_gga(nmea_t *handle, char *const *fields);
static void         nmea_rmc(nmea_t *handle, char *const *fields);
static void         nmea_heading(nmea_t *handle, const char *field, uint32_t bit, uint16_t *heading);
static void         nmea_dpt(nmea_t *handle, char *const *fields);
static void         nmea_mtw(nmea_t *handle, char *const *fields);
static nmea_field_t nmea_time(nmea_data_t *data, const char *field);
static nmea_field_t nmea_date(nmea_data_t *data, const char *field);
static nmea_field_t nmea_position(nmea_data_t *data, char *const *fields);
static bool         nmea_degrees(const char *field, int32_t max, int32_t *value);
static nmea_field_t nmea_value(const char *field, uint32_t decimals, int32_t min, int32_t max,
                               int32_t *value);
static bool         nmea_number(const char *field, uint32_t decimals, int32_t *value);
static uint32_t     nmea_hex(char c);
static void         nmea_mark(nmea_t *handle, uint32_t bit, nmea_field_t found);

/*
 * ****************************************************************************************************
 * Public function implementations
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief Start receiving on a UART, by DMA into memory, round and round.
 *
 * @param[out] handle  The receiver's handle.
 * @param[in]  huart   A UART CubeMX has set up, with a DMA on its receive.
 * @param[out] memory  The buffer the DMA writes. It must stay, as a global does.
 * @param[in]  size    Its size in bytes, NMEA_SIZE_MIN at least.
 * @return NMEA_ERR_NONE, or the NMEA_ERR_ value that says what went wrong.
 */
nmea_err_t nmea_init(nmea_t *handle, UART_HandleTypeDef *huart, uint8_t *memory, uint16_t size)
{
    nmea_err_t err = NMEA_ERR_INVALID;

    assert_param(handle != NULL);
    assert_param(huart != NULL);
    assert_param(memory != NULL);

    /* Not set up until it has worked. */
    handle->huart = NULL;

    /* Runs once. A check that fails breaks out to the one return at the end. */
    do
    {
        if ((size < NMEA_SIZE_MIN) || (huart->hdmarx == NULL))
        {
            break;
        }

        /* A reception left running by an init before ends first, so none of
           its events comes after the handle is cleared. */
        (void)HAL_UART_AbortReceive(huart);

        /* Set before the start: an event may come before it returns. */
        (void)memset(handle, 0, sizeof(nmea_t));
        handle->huart  = huart;
        handle->memory = memory;
        handle->size   = size;

        /* The HAL gives an event half way, at the end, and whenever the line
           goes idle, and nmea_irq() takes each from the callback. */
        if (HAL_UARTEx_ReceiveToIdle_DMA(huart, memory, size) != HAL_OK)
        {
            handle->huart = NULL;
            err           = NMEA_ERR_HAL;
            break;
        }

        err = NMEA_ERR_NONE;
    }
    while (false);

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Read the sentences that have come in, and copy the values out. Not from an interrupt.
 *
 * @param[in,out] handle  Handle from nmea_init().
 * @param[out]    data    Where the values go. All 0 for a handle not set up.
 * @return The NMEA_ bits of the values the sentences read brought, or said they
 *         have none of. 0 when nothing came, and for a handle not set up.
 */
uint32_t nmea_read(nmea_t *handle, nmea_data_t *data)
{
    uint32_t fresh = 0U;
    uint16_t head;
    bool     stopped;

    assert_param(handle != NULL);
    assert_param(data != NULL);

    if (handle->huart == NULL)
    {
        (void)memset(data, 0, sizeof(nmea_data_t));
    }
    else
    {
        /* Looked at before head: a reception seen stopped here has no bytes
           after the ones read below. */
        stopped       = (handle->huart->RxState != HAL_UART_STATE_BUSY_RX);
        head          = handle->head;
        handle->fresh = 0U;

        /* The interrupt only says how far the DMA has written. The sentences
           are read here, so it stays short. */
        while (handle->tail != head)
        {
            nmea_char(handle, (char)handle->memory[handle->tail]);
            handle->tail++;

            if (handle->tail == handle->size)
            {
                handle->tail = 0U;
            }
        }

        /* Noise or a framing error makes the HAL stop the reception, with no
           event after it. It starts again here, at the start of memory. A
           sentence under way goes on, and if bytes were lost meanwhile, its
           checksum says so. If the HAL refuses, the next call tries again. */
        if (stopped)
        {
            handle->head  = 0U;
            handle->tail  = 0U;
            handle->start = 0U;
            (void)HAL_UARTEx_ReceiveToIdle_DMA(handle->huart, handle->memory, handle->size);
        }

        *data = handle->data;
        fresh = handle->fresh;
    }

    return fresh;
}

/*****************************************************************************************************/
/**
 * @brief Hand on the UART's receive event. Call it from HAL_UARTEx_RxEventCallback().
 *
 * @param[in,out] handle  Handle from nmea_init().
 * @param[in]     size    The Size the callback was given: where the DMA has written to.
 */
void nmea_irq(nmea_t *handle, uint16_t size)
{
    uint32_t head;

    assert_param(handle != NULL);

    if (handle->huart != NULL)
    {
        /* size counts from where this reception began. At the end of memory, a
           circular DMA goes on from its start. */
        head = (uint32_t)handle->start + size;

        if (head >= handle->size)
        {
            head = 0U;
        }

        handle->head = (uint16_t)head;

        /* A DMA that is not circular stops at every event but the one half
           way. It goes on at once from where it stopped, so no byte is lost. */
        if (handle->huart->RxState != HAL_UART_STATE_BUSY_RX)
        {
            handle->start = (uint16_t)head;
            (void)HAL_UARTEx_ReceiveToIdle_DMA(handle->huart, &handle->memory[head],
                                               (uint16_t)(handle->size - head));
        }
    }
}

/*
 * ****************************************************************************************************
 * Private function implementations
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief Take one character into the line, and read the line once it ends.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     c       The character.
 */
static void nmea_char(nmea_t *handle, char c)
{
    if (c == '$')
    {
        /* A sentence cut short by the next one. */
        if (handle->length != 0U)
        {
            handle->errors++;
        }

        handle->line[0] = c;
        handle->length  = 1U;
    }
    else if (handle->length == 0U)
    {
        /* Between sentences: line ends, and anything that is not a sentence. */
    }
    else if ((c == '\r') || (c == '\n'))
    {
        nmea_sentence(handle);
        handle->length = 0U;
    }
    else if (handle->length == NMEA_LINE_MAX)
    {
        /* Too long to be a sentence: its end was lost. */
        handle->errors++;
        handle->length = 0U;
    }
    else
    {
        handle->line[handle->length] = c;
        handle->length++;
    }
}

/*****************************************************************************************************/
/**
 * @brief Check the line's checksum, cut it into fields, and read the sentences nmea knows.
 *
 * @param[in,out] handle  The receiver, with a whole line.
 */
static void nmea_sentence(nmea_t *handle)
{
    char     *fields[NMEA_FIELDS];
    char     *line  = handle->line;
    uint32_t length = handle->length;
    uint32_t count  = 1U;
    uint32_t sum    = 0U;
    uint32_t i;

    /* Runs once. A check that fails breaks out to the one return at the end. */
    do
    {
        if ((length < NMEA_SHORTEST) || (line[length - 3U] != '*'))
        {
            handle->errors++;
            break;
        }

        /* Every character between $ and *. nmea_hex() gives 0x100 for one that
           is not a hex digit, which no sum, at most 0xFF, matches. */
        for (i = 1U; i < (length - 3U); i++)
        {
            sum ^= (uint32_t)(uint8_t)line[i];
        }

        if (((nmea_hex(line[length - 2U]) * 16U) + nmea_hex(line[length - 1U])) != sum)
        {
            handle->errors++;
            break;
        }

        handle->sentences++;

        /* Cut at each comma. The fields a sentence does not have point at the
           end of the line, so they read as empty. */
        line[length - 3U] = '\0';
        fields[0]         = &line[1];

        for (i = 1U; i < (length - 3U); i++)
        {
            if (line[i] == ',')
            {
                line[i] = '\0';

                if (count < NMEA_FIELDS)
                {
                    fields[count] = &line[i + 1U];
                    count++;
                }
            }
        }

        for (; count < NMEA_FIELDS; count++)
        {
            fields[count] = &line[length - 3U];
        }

        /* The address: the talker's two letters, as GP, GN or HC, then the
           sentence's three. */
        if (strlen(fields[0]) != 5U)
        {
            break;
        }

        if (memcmp(&fields[0][2], "GGA", 3U) == 0)
        {
            nmea_gga(handle, fields);
        }
        else if (memcmp(&fields[0][2], "RMC", 3U) == 0)
        {
            nmea_rmc(handle, fields);
        }
        else if (memcmp(&fields[0][2], "HDT", 3U) == 0)
        {
            nmea_heading(handle, fields[1], NMEA_HEADING_TRUE, &handle->data.heading_true);
        }
        else if (memcmp(&fields[0][2], "HDM", 3U) == 0)
        {
            nmea_heading(handle, fields[1], NMEA_HEADING_MAGNETIC,
                         &handle->data.heading_magnetic);
        }
        else if (memcmp(&fields[0][2], "DPT", 3U) == 0)
        {
            nmea_dpt(handle, fields);
        }
        else if (memcmp(&fields[0][2], "MTW", 3U) == 0)
        {
            nmea_mtw(handle, fields);
        }
        else
        {
            /* One nmea does not read, as GSV or VTG. */
        }
    }
    while (false);
}

/*****************************************************************************************************/
/**
 * @brief GGA: the time, the position, the altitude and the fix.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     fields  The sentence's fields.
 */
static void nmea_gga(nmea_t *handle, char *const *fields)
{
    int32_t      fix        = 0;
    int32_t      satellites = 0;
    int32_t      hdop       = 0;
    int32_t      altitude   = 0;
    nmea_field_t found;
    nmea_field_t position;
    nmea_field_t height;

    nmea_mark(handle, NMEA_TIME, nmea_time(&handle->data, fields[1]));

    /* The fix is always sent. Satellites and hdop may be left empty without
       one, and read as 0. */
    found = nmea_value(fields[6], 0U, 0, 8, &fix);

    if ((found != NMEA_FIELD_GOOD) ||
        (nmea_value(fields[7], 0U, 0, UINT8_MAX, &satellites) == NMEA_FIELD_BAD) ||
        (nmea_value(fields[8], 2U, 0, UINT16_MAX, &hdop) == NMEA_FIELD_BAD))
    {
        found = NMEA_FIELD_BAD;
    }
    else
    {
        handle->data.fix        = (uint8_t)fix;
        handle->data.satellites = (uint8_t)satellites;
        handle->data.hdop       = (uint16_t)hdop;
    }

    nmea_mark(handle, NMEA_FIX, found);

    /* With no fix, some receivers still send the last position. */
    if ((found == NMEA_FIELD_GOOD) && (fix == 0))
    {
        position = NMEA_FIELD_EMPTY;
        height   = NMEA_FIELD_EMPTY;
    }
    else
    {
        position = nmea_position(&handle->data, &fields[2]);
        height   = nmea_value(fields[9], 3U, INT32_MIN, INT32_MAX, &altitude);
    }

    if (height == NMEA_FIELD_GOOD)
    {
        handle->data.altitude = altitude;
    }

    nmea_mark(handle, NMEA_POSITION, position);
    nmea_mark(handle, NMEA_ALTITUDE, height);
}

/*****************************************************************************************************/
/**
 * @brief RMC: the time, the date, the position, the speed and the course.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     fields  The sentence's fields.
 */
static void nmea_rmc(nmea_t *handle, char *const *fields)
{
    int32_t      knots    = 0;
    int32_t      course   = 0;
    nmea_field_t position = NMEA_FIELD_EMPTY;
    nmea_field_t speed    = NMEA_FIELD_EMPTY;
    nmea_field_t heading  = NMEA_FIELD_EMPTY;

    nmea_mark(handle, NMEA_TIME, nmea_time(&handle->data, fields[1]));
    nmea_mark(handle, NMEA_DATE, nmea_date(&handle->data, fields[9]));

    /* A is a fix. V, void, says the rest is not to be used. */
    if (strcmp(fields[2], "A") == 0)
    {
        position = nmea_position(&handle->data, &fields[3]);
        speed    = nmea_value(fields[7], 3U, 0, NMEA_KNOTS_MAX, &knots);
        heading  = nmea_value(fields[8], 2U, 0, NMEA_CIRCLE, &course);
    }

    if (speed == NMEA_FIELD_GOOD)
    {
        handle->data.speed = (((uint32_t)knots * NMEA_KNOT_TIMES) + (NMEA_KNOT_PARTS / 2U)) /
                             NMEA_KNOT_PARTS;
    }

    if (heading == NMEA_FIELD_GOOD)
    {
        handle->data.course = (uint16_t)course;
    }

    nmea_mark(handle, NMEA_POSITION, position);
    nmea_mark(handle, NMEA_SPEED, speed);
    nmea_mark(handle, NMEA_COURSE, heading);
}

/*****************************************************************************************************/
/**
 * @brief HDT or HDM: a heading, true or magnetic.
 *
 * @param[in,out] handle   The receiver.
 * @param[in]     field    The heading's field.
 * @param[in]     bit      NMEA_HEADING_TRUE or NMEA_HEADING_MAGNETIC.
 * @param[out]    heading  Where it goes in the handle.
 */
static void nmea_heading(nmea_t *handle, const char *field, uint32_t bit, uint16_t *heading)
{
    int32_t      value = 0;
    nmea_field_t found = nmea_value(field, 2U, 0, NMEA_CIRCLE, &value);

    if (found == NMEA_FIELD_GOOD)
    {
        *heading = (uint16_t)value;
    }

    nmea_mark(handle, bit, found);
}

/*****************************************************************************************************/
/**
 * @brief DPT: the depth under the transducer, and its offset.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     fields  The sentence's fields.
 */
static void nmea_dpt(nmea_t *handle, char *const *fields)
{
    int32_t      depth  = 0;
    int32_t      offset = 0;
    nmea_field_t found  = nmea_value(fields[1], 3U, 0, INT32_MAX, &depth);

    /* A sounder with no offset set leaves it empty, and it reads as 0. */
    if ((found == NMEA_FIELD_GOOD) &&
        (nmea_value(fields[2], 3U, INT32_MIN, INT32_MAX, &offset) == NMEA_FIELD_BAD))
    {
        found = NMEA_FIELD_BAD;
    }

    if (found == NMEA_FIELD_GOOD)
    {
        handle->data.depth        = (uint32_t)depth;
        handle->data.depth_offset = offset;
    }

    nmea_mark(handle, NMEA_DEPTH, found);
}

/*****************************************************************************************************/
/**
 * @brief MTW: the water temperature.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     fields  The sentence's fields.
 */
static void nmea_mtw(nmea_t *handle, char *const *fields)
{
    int32_t      temperature = 0;
    nmea_field_t found       = nmea_value(fields[1], 2U, INT16_MIN, INT16_MAX, &temperature);

    if (found == NMEA_FIELD_GOOD)
    {
        handle->data.water_temperature = (int16_t)temperature;
    }

    nmea_mark(handle, NMEA_WATER_TEMPERATURE, found);
}

/*****************************************************************************************************/
/**
 * @brief Read a time, hhmmss with up to three places of a second.
 *
 * @param[in,out] data   The values.
 * @param[in]     field  The time's field.
 * @return How the field read. data changes only if it is GOOD.
 */
static nmea_field_t nmea_time(nmea_data_t *data, const char *field)
{
    int32_t      value  = 0;
    nmea_field_t found  = nmea_value(field, 3U, 0, NMEA_TIME_MAX, &value);
    uint32_t     minute = ((uint32_t)value / 100000U) % 100U;
    uint32_t     second = ((uint32_t)value / 1000U) % 100U;

    /* Up to 60 seconds, for a leap second. */
    if ((minute > 59U) || (second > 60U))
    {
        found = NMEA_FIELD_BAD;
    }

    if (found == NMEA_FIELD_GOOD)
    {
        data->hour        = (uint8_t)(value / 10000000);
        data->minute      = (uint8_t)minute;
        data->second      = (uint8_t)second;
        data->millisecond = (uint16_t)(value % 1000);
    }

    return found;
}

/*****************************************************************************************************/
/**
 * @brief Read a date, ddmmyy.
 *
 * @param[in,out] data   The values.
 * @param[in]     field  The date's field.
 * @return How the field read. data changes only if it is GOOD.
 */
static nmea_field_t nmea_date(nmea_data_t *data, const char *field)
{
    int32_t      value = 0;
    nmea_field_t found = nmea_value(field, 0U, 0, NMEA_DATE_MAX, &value);
    int32_t      day   = value / 10000;
    int32_t      month = (value / 100) % 100;
    int32_t      year  = value % 100;

    if ((found == NMEA_FIELD_GOOD) && ((day == 0) || (month == 0) || (month > 12)))
    {
        found = NMEA_FIELD_BAD;
    }

    if (found == NMEA_FIELD_GOOD)
    {
        data->day   = (uint8_t)day;
        data->month = (uint8_t)month;

        /* Two digits of year: GPS began in 1980, so 80 to 99 are 1980 to 1999. */
        data->year = (uint16_t)((year < 80) ? (2000 + year) : (1900 + year));
    }

    return found;
}

/*****************************************************************************************************/
/**
 * @brief Read a latitude and a longitude, with their hemispheres.
 *
 * @param[in,out] data    The values.
 * @param[in]     fields  Four fields: latitude, N or S, longitude, E or W.
 * @return EMPTY with neither, GOOD with both, BAD if any of the four does not
 *         read. data changes only if it is GOOD.
 */
static nmea_field_t nmea_position(nmea_data_t *data, char *const *fields)
{
    nmea_field_t found     = NMEA_FIELD_EMPTY;
    int32_t      latitude  = 0;
    int32_t      longitude = 0;
    char         north     = fields[1][0];
    char         east      = fields[3][0];

    if ((fields[0][0] != '\0') || (fields[2][0] != '\0'))
    {
        found = NMEA_FIELD_BAD;

        if (nmea_degrees(fields[0], 90, &latitude) && nmea_degrees(fields[2], 180, &longitude) &&
            ((north == 'N') || (north == 'S')) && ((east == 'E') || (east == 'W')))
        {
            data->latitude  = (north == 'S') ? -latitude : latitude;
            data->longitude = (east == 'W') ? -longitude : longitude;
            found             = NMEA_FIELD_GOOD;
        }
    }

    return found;
}

/*****************************************************************************************************/
/**
 * @brief Read ddmm.mmmmm or dddmm.mmmmm as 1e-7 degrees.
 *
 * @param[in]  field  The text.
 * @param[in]  max    The most degrees it may be, 90 or 180.
 * @param[out] value  1e-7 degrees, rounded to the nearest.
 * @return true if it reads and is in range.
 */
static bool nmea_degrees(const char *field, int32_t max, int32_t *value)
{
    int32_t raw     = 0;
    bool    good    = (nmea_value(field, 5U, 0, max * NMEA_DEGREE, &raw) == NMEA_FIELD_GOOD);
    int32_t minutes = raw % NMEA_DEGREE;

    /* The degrees stay as they are. A hundred thousandth of a minute is 100/60
       of a 1e-7 degree: 5/3, rounded. */
    *value = (raw - minutes) + (((minutes * 5) + 1) / 3);

    return good && (minutes < NMEA_MINUTES);
}

/*****************************************************************************************************/
/**
 * @brief Read a field as a whole number of hundredths, thousandths or what decimals says.
 *
 * @param[in]  field     The text.
 * @param[in]  decimals  The places kept: 2 reads 1.5 as 150.
 * @param[in]  min       The least it may be.
 * @param[in]  max       The most it may be.
 * @param[out] value     The number, or 0 for an empty field.
 * @return EMPTY, GOOD, or BAD for text that does not read or a number out of range.
 */
static nmea_field_t nmea_value(const char *field, uint32_t decimals, int32_t min, int32_t max,
                               int32_t *value)
{
    nmea_field_t found  = NMEA_FIELD_EMPTY;
    int32_t      number = 0;

    if (field[0] != '\0')
    {
        found = NMEA_FIELD_BAD;

        if (nmea_number(field, decimals, &number) && (number >= min) && (number <= max))
        {
            found = NMEA_FIELD_GOOD;
        }
    }

    *value = number;

    return found;
}

/*****************************************************************************************************/
/**
 * @brief Read text as a decimal number, kept to decimals places and rounded.
 *
 * @param[in]  field     The text: an optional -, digits, and an optional point.
 * @param[in]  decimals  The places kept.
 * @param[out] value     The number times 10^decimals.
 * @return true if it reads, and fits an int32_t.
 */
static bool nmea_number(const char *field, uint32_t decimals, int32_t *value)
{
    const char *c        = field;
    bool        good     = true;
    bool        digits   = false;
    bool        point    = false;
    bool        negative = (*c == '-');
    uint32_t    places   = 0U;
    int32_t     number   = 0;

    if (negative)
    {
        c++;
    }

    for (; good && (*c != '\0'); c++)
    {
        if ((*c == '.') && !point)
        {
            point = true;
        }
        else if ((*c < '0') || (*c > '9'))
        {
            good = false;
        }
        else if (point && (places >= decimals))
        {
            /* Past the places kept, the first digit rounds, and the rest go. */
            if ((places == decimals) && (*c >= '5'))
            {
                number++;
            }

            places = decimals + 1U;
            digits = true;
        }
        else if (number > NMEA_NUMBER_MAX)
        {
            good = false;
        }
        else
        {
            number  = (number * 10) + (int32_t)(*c - '0');
            places += point ? 1U : 0U;
            digits  = true;
        }
    }

    /* Fewer places than kept: 1.5 kept to 3 is 1500. */
    while (good && (places < decimals))
    {
        if (number > NMEA_NUMBER_MAX)
        {
            good = false;
        }
        else
        {
            number *= 10;
            places++;
        }
    }

    *value = negative ? -number : number;

    return good && digits;
}

/*****************************************************************************************************/
/**
 * @brief The value of a hex digit, either case.
 *
 * @param[in] c  The character.
 * @return 0 to 15, or 0x100 for a character that is not a hex digit.
 */
static uint32_t nmea_hex(char c)
{
    uint32_t value = 0x100U;

    if ((c >= '0') && (c <= '9'))
    {
        value = (uint32_t)(c - '0');
    }
    else if ((c >= 'A') && (c <= 'F'))
    {
        value = (uint32_t)(c - 'A') + 10U;
    }
    else if ((c >= 'a') && (c <= 'f'))
    {
        value = (uint32_t)(c - 'a') + 10U;
    }
    else
    {
        /* Not a hex digit. */
    }

    return value;
}

/*****************************************************************************************************/
/**
 * @brief Mark a value as held or not, and as new, or count one that did not read.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     bit     The value's NMEA_ bit.
 * @param[in]     found   How its fields read.
 */
static void nmea_mark(nmea_t *handle, uint32_t bit, nmea_field_t found)
{
    if (found == NMEA_FIELD_GOOD)
    {
        handle->data.valid |= bit;
        handle->fresh      |= bit;
    }
    else if (found == NMEA_FIELD_EMPTY)
    {
        handle->data.valid &= ~bit;
        handle->fresh      |= bit;
    }
    else
    {
        /* The value is left as it was. The rest of the sentence still counts. */
        handle->errors++;
    }
}
