/**
 * @file        nmea.c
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

/* The fields read from a sentence, its address among them: what the longest
   sentence here needs. GSV has four satellites and a signal, GSA twelve and the
   VDOP after them, RMB the arrival, and MDA the dew point. */
#if NMEA_USE_SATELLITES
#define NMEA_FIELDS             21U
#elif NMEA_USE_ACCURACY
#define NMEA_FIELDS             18U
#elif NMEA_USE_ROUTE
#define NMEA_FIELDS             14U
#else
#define NMEA_FIELDS             12U
#endif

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

/* What a thousandth of a unit is in mm/s, and a thousandth of a nautical mile in
   m, as times and parts: 463 times, 250 parts is 1.852. A knot is a nautical
   mile an hour, and a mile an hour is 0.44704 m/s. */
#define NMEA_KNOTS              463U, 900U
#define NMEA_KMH                5U, 18U
#define NMEA_MPH                1397U, 3125U
#define NMEA_SAME               1U, 1U
#define NMEA_MILES              463U, 250U

/* The most thousandths of a unit, so that 1.852 times as many still fit. */
#define NMEA_SCALED_MAX         1000000000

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

/*****************************************************************************************************/
/**
 * @brief A sentence nmea reads: its three letters, and who reads it.
 */
typedef struct
{
    char name[4];
    void (*read)(nmea_t *handle, char *const *fields);

} nmea_reader_t;

/*
 * ****************************************************************************************************
 * Private function prototypes
 * ****************************************************************************************************
*/

static void         nmea_char(nmea_t *handle, char c);
static void         nmea_sentence(nmea_t *handle);
static void         nmea_dispatch(nmea_t *handle, char *const *fields);
#if NMEA_USE_GNSS
static void         nmea_gga(nmea_t *handle, char *const *fields);
static void         nmea_gns(nmea_t *handle, char *const *fields);
static void         nmea_rmc(nmea_t *handle, char *const *fields);
static void         nmea_gll(nmea_t *handle, char *const *fields);
static void         nmea_vtg(nmea_t *handle, char *const *fields);
static void         nmea_zda(nmea_t *handle, char *const *fields);
static void         nmea_fix(nmea_t *handle, char *const *fields, nmea_field_t found, uint8_t fix);
static void         nmea_where(nmea_t *handle, char *const *fields, bool good);
static void         nmea_motion(nmea_t *handle, const char *speed, const char *course, bool good);
static nmea_field_t nmea_time(nmea_data_t *data, const char *field);
static nmea_field_t nmea_date(nmea_data_t *data, const char *field);
#endif
#if NMEA_USE_ACCURACY
static void         nmea_gsa(nmea_t *handle, char *const *fields);
static void         nmea_gst(nmea_t *handle, char *const *fields);
#endif
#if NMEA_USE_SATELLITES
static void         nmea_gsv(nmea_t *handle, char *const *fields);
static void         nmea_set_begins(nmea_t *handle, char system, uint8_t signal);
static void         nmea_set_ends(nmea_t *handle, char system, uint8_t signal, bool none);
static void         nmea_satellite(nmea_t *handle, char *const *fields, char system, uint8_t signal);
#endif
#if NMEA_USE_HEADING
static void         nmea_hdt(nmea_t *handle, char *const *fields);
static void         nmea_hdm(nmea_t *handle, char *const *fields);
static void         nmea_hdg(nmea_t *handle, char *const *fields);
static void         nmea_rot(nmea_t *handle, char *const *fields);
static void         nmea_rsa(nmea_t *handle, char *const *fields);
static nmea_field_t nmea_east(char *const *fields, int16_t *value);
#endif
#if NMEA_USE_WATER
static void         nmea_dpt(nmea_t *handle, char *const *fields);
static void         nmea_dbt(nmea_t *handle, char *const *fields);
static void         nmea_mtw(nmea_t *handle, char *const *fields);
static void         nmea_vhw(nmea_t *handle, char *const *fields);
static void         nmea_vlw(nmea_t *handle, char *const *fields);
#endif
#if NMEA_USE_WIND
static void         nmea_mwv(nmea_t *handle, char *const *fields);
static void         nmea_mwd(nmea_t *handle, char *const *fields);
static void         nmea_wind(nmea_t *handle, uint32_t bit, nmea_wind_t *wind, char *const *fields,
                              const char *angle, bool good);
#endif
#if NMEA_USE_WEATHER
static void         nmea_mda(nmea_t *handle, char *const *fields);
#endif
#if NMEA_USE_ROUTE
static void         nmea_rmb(nmea_t *handle, char *const *fields);
#endif
#if NMEA_USE_GNSS || NMEA_USE_ROUTE
static nmea_field_t nmea_position(char *const *fields, int32_t *latitude, int32_t *longitude);
static bool         nmea_degrees(const char *field, int32_t max, int32_t *value);
#endif
#if NMEA_USE_GNSS || NMEA_USE_HEADING || NMEA_USE_WIND || NMEA_USE_ROUTE
static nmea_field_t nmea_angle(const char *field, uint16_t *angle);
#endif
#if NMEA_USE_HEADING || NMEA_USE_WATER || NMEA_USE_WEATHER
static nmea_field_t nmea_small(const char *field, int16_t *value);
#endif
#if NMEA_USE_GNSS || NMEA_USE_WATER || NMEA_USE_WIND || NMEA_USE_ROUTE
static nmea_field_t nmea_scaled(const char *field, uint32_t times, uint32_t parts, uint32_t *value);
#endif
#if NMEA_USE_GNSS || NMEA_USE_ACCURACY || NMEA_USE_WIND || NMEA_USE_ROUTE
static nmea_field_t nmea_both(nmea_field_t first, nmea_field_t second);
#endif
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
    handle->priv.huart = NULL;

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
        handle->priv.huart  = huart;
        handle->priv.memory = memory;
        handle->priv.size   = size;

        /* The HAL gives an event half way, at the end, and whenever the line
           goes idle, and nmea_irq() takes each from the callback. */
        if (HAL_UARTEx_ReceiveToIdle_DMA(huart, memory, size) != HAL_OK)
        {
            handle->priv.huart = NULL;
            err                = NMEA_ERR_HAL;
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

    if (handle->priv.huart == NULL)
    {
        (void)memset(data, 0, sizeof(nmea_data_t));
    }
    else
    {
        /* Looked at before head: a reception seen stopped here has no bytes
           after the ones read below. */
        stopped            = (handle->priv.huart->RxState != HAL_UART_STATE_BUSY_RX);
        head               = handle->priv.head;
        handle->priv.fresh = 0U;

        /* The interrupt only says how far the DMA has written. The sentences
           are read here, so it stays short. */
        while (handle->priv.tail != head)
        {
            nmea_char(handle, (char)handle->priv.memory[handle->priv.tail]);
            handle->priv.tail++;

            if (handle->priv.tail == handle->priv.size)
            {
                handle->priv.tail = 0U;
            }
        }

        /* Noise or a framing error makes the HAL stop the reception, with no
           event after it. It starts again here, at the start of memory. A
           sentence under way goes on, and if bytes were lost meanwhile, its
           checksum says so. If the HAL refuses, the next call tries again. */
        if (stopped)
        {
            handle->priv.head  = 0U;
            handle->priv.tail  = 0U;
            handle->priv.start = 0U;
            (void)HAL_UARTEx_ReceiveToIdle_DMA(handle->priv.huart, handle->priv.memory,
                                               handle->priv.size);
        }

        *data = handle->data;
        fresh = handle->priv.fresh;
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

    if (handle->priv.huart != NULL)
    {
        /* size counts from where this reception began. At the end of memory, a
           circular DMA goes on from its start. */
        head = (uint32_t)handle->priv.start + size;

        if (head >= handle->priv.size)
        {
            head = 0U;
        }

        handle->priv.head = (uint16_t)head;

        /* A DMA that is not circular stops at every event but the one half
           way. It goes on at once from where it stopped, so no byte is lost. */
        if (handle->priv.huart->RxState != HAL_UART_STATE_BUSY_RX)
        {
            handle->priv.start = (uint16_t)head;
            (void)HAL_UARTEx_ReceiveToIdle_DMA(handle->priv.huart, &handle->priv.memory[head],
                                               (uint16_t)(handle->priv.size - head));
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
        if (handle->priv.length != 0U)
        {
            handle->data.errors++;
        }

        handle->priv.line[0] = c;
        handle->priv.length  = 1U;
    }
    else if (handle->priv.length == 0U)
    {
        /* Between sentences: line ends, and anything that is not a sentence. */
    }
    else if ((c == '\r') || (c == '\n'))
    {
        nmea_sentence(handle);
        handle->priv.length = 0U;
    }
    else if (handle->priv.length == NMEA_LINE_MAX)
    {
        /* Too long to be a sentence: its end was lost. */
        handle->data.errors++;
        handle->priv.length = 0U;
    }
    else
    {
        handle->priv.line[handle->priv.length] = c;
        handle->priv.length++;
    }
}

/*****************************************************************************************************/
/**
 * @brief Check the line's checksum, cut it into fields, and hand them to the sentence's reader.
 *
 * @param[in,out] handle  The receiver, with a whole line.
 */
static void nmea_sentence(nmea_t *handle)
{
    char     *fields[NMEA_FIELDS];
    char     *line  = handle->priv.line;
    uint32_t length = handle->priv.length;
    uint32_t count  = 1U;
    uint32_t sum    = 0U;
    uint32_t i;

    /* Runs once. A check that fails breaks out to the one return at the end. */
    do
    {
        if ((length < NMEA_SHORTEST) || (line[length - 3U] != '*'))
        {
            handle->data.errors++;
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
            handle->data.errors++;
            break;
        }

        handle->data.sentences++;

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

#if NMEA_USE_SATELLITES
        handle->priv.fields = (uint8_t)count;
#endif

        for (; count < NMEA_FIELDS; count++)
        {
            fields[count] = &line[length - 3U];
        }

        /* The address: the talker's two letters, as GP, GN or HC, then the
           sentence's three. P starts a maker's own sentence. */
        if ((strlen(fields[0]) == 5U) && (fields[0][0] != 'P'))
        {
            nmea_dispatch(handle, fields);
        }
    }
    while (false);
}

/*****************************************************************************************************/
/**
 * @brief Hand a sentence to the function that reads its kind.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     fields  The sentence's fields, the address first.
 */
static void nmea_dispatch(nmea_t *handle, char *const *fields)
{
    /* By the three letters after the talker. */
    static const nmea_reader_t readers[] = {
#if NMEA_USE_GNSS
        { "GGA", nmea_gga },
        { "GNS", nmea_gns },
        { "RMC", nmea_rmc },
        { "GLL", nmea_gll },
        { "VTG", nmea_vtg },
        { "ZDA", nmea_zda },
#endif
#if NMEA_USE_ACCURACY
        { "GSA", nmea_gsa },
        { "GST", nmea_gst },
#endif
#if NMEA_USE_SATELLITES
        { "GSV", nmea_gsv },
#endif
#if NMEA_USE_HEADING
        { "HDT", nmea_hdt },
        { "THS", nmea_hdt },
        { "HDM", nmea_hdm },
        { "HDG", nmea_hdg },
        { "ROT", nmea_rot },
        { "RSA", nmea_rsa },
#endif
#if NMEA_USE_WATER
        { "DPT", nmea_dpt },
        { "DBT", nmea_dbt },
        { "MTW", nmea_mtw },
        { "VHW", nmea_vhw },
        { "VLW", nmea_vlw },
#endif
#if NMEA_USE_WIND
        { "MWV", nmea_mwv },
        { "MWD", nmea_mwd },
#endif
#if NMEA_USE_WEATHER
        { "MDA", nmea_mda },
#endif
#if NMEA_USE_ROUTE
        { "RMB", nmea_rmb },
#endif
    };

    uint32_t i;

    /* One nmea does not read, or whose group is off, is passed by. */
    for (i = 0U; i < (sizeof(readers) / sizeof(readers[0])); i++)
    {
        if (memcmp(&fields[0][2], readers[i].name, 3U) == 0)
        {
            readers[i].read(handle, fields);
            break;
        }
    }
}

#if NMEA_USE_GNSS

/*****************************************************************************************************/
/**
 * @brief GGA: the time, the position, the altitude and the fix.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     fields  The sentence's fields.
 */
static void nmea_gga(nmea_t *handle, char *const *fields)
{
    int32_t      fix   = 0;
    nmea_field_t found = nmea_value(fields[6], 0U, 0, 8, &fix);

    nmea_fix(handle, fields, found, (uint8_t)fix);
}

/*****************************************************************************************************/
/**
 * @brief GNS: the same as GGA, from a receiver of several systems.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     fields  The sentence's fields.
 */
static void nmea_gns(nmea_t *handle, char *const *fields)
{
    /* One letter for each system, here from no fix to the best, and the number
       GGA has for the same. The best of them is the fix. */
    static const char    letters[] = "NSMEADPFR";
    static const uint8_t numbers[] = { 0U, 8U, 7U, 6U, 1U, 2U, 3U, 5U, 4U };

    nmea_field_t found = (fields[6][0] != '\0') ? NMEA_FIELD_GOOD : NMEA_FIELD_BAD;
    uint32_t     best  = 0U;
    uint32_t     rank;
    const char   *mode;
    const char   *letter;

    for (mode = fields[6]; *mode != '\0'; mode++)
    {
        letter = strchr(letters, *mode);

        if (letter == NULL)
        {
            found = NMEA_FIELD_BAD;
        }
        else
        {
            rank = (uint32_t)(letter - letters);
            best = (rank > best) ? rank : best;
        }
    }

    nmea_fix(handle, fields, found, numbers[best]);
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
    /* A is a fix. V, void, says the rest is not to be used. */
    bool good = (strcmp(fields[2], "A") == 0);

    nmea_mark(handle, NMEA_TIME, nmea_time(&handle->data, fields[1]));
    nmea_mark(handle, NMEA_DATE, nmea_date(&handle->data, fields[9]));
    nmea_where(handle, &fields[3], good);
    nmea_motion(handle, fields[7], fields[8], good);
}

/*****************************************************************************************************/
/**
 * @brief GLL: the position and the time.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     fields  The sentence's fields.
 */
static void nmea_gll(nmea_t *handle, char *const *fields)
{
    nmea_mark(handle, NMEA_TIME, nmea_time(&handle->data, fields[5]));
    nmea_where(handle, &fields[1], (strcmp(fields[6], "A") == 0));
}

/*****************************************************************************************************/
/**
 * @brief VTG: the course and the speed.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     fields  The sentence's fields.
 */
static void nmea_vtg(nmea_t *handle, char *const *fields)
{
    /* The mode came with NMEA 2.3, and N is no fix. Before that it is empty. */
    nmea_motion(handle, fields[5], fields[1], (strcmp(fields[9], "N") != 0));
}

/*****************************************************************************************************/
/**
 * @brief ZDA: the time, and the date with all of its year.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     fields  The sentence's fields.
 */
static void nmea_zda(nmea_t *handle, char *const *fields)
{
    int32_t      day   = 0;
    int32_t      month = 0;
    int32_t      year  = 0;
    nmea_field_t found = nmea_both(nmea_value(fields[2], 0U, 1, 31, &day),
                                   nmea_value(fields[3], 0U, 1, 12, &month));

    found = nmea_both(found, nmea_value(fields[4], 0U, 1980, 2079, &year));

    if (found == NMEA_FIELD_GOOD)
    {
        handle->data.day   = (uint8_t)day;
        handle->data.month = (uint8_t)month;
        handle->data.year  = (uint16_t)year;
    }

    nmea_mark(handle, NMEA_TIME, nmea_time(&handle->data, fields[1]));
    nmea_mark(handle, NMEA_DATE, found);
}

/*****************************************************************************************************/
/**
 * @brief What GGA and GNS share, which is all but how they say the fix.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     fields  The sentence's fields.
 * @param[in]     found   How the fix read.
 * @param[in]     fix     The fix, as GGA numbers it.
 */
static void nmea_fix(nmea_t *handle, char *const *fields, nmea_field_t found, uint8_t fix)
{
    int32_t      satellites = 0;
    int32_t      hdop       = 0;
    int32_t      altitude   = 0;
    nmea_field_t height     = NMEA_FIELD_EMPTY;
    bool         good;

    /* The fix is always sent. Satellites and hdop may be left empty without
       one, and read as 0. */
    if ((found != NMEA_FIELD_GOOD) ||
        (nmea_value(fields[7], 0U, 0, UINT8_MAX, &satellites) == NMEA_FIELD_BAD) ||
        (nmea_value(fields[8], 2U, 0, UINT16_MAX, &hdop) == NMEA_FIELD_BAD))
    {
        nmea_mark(handle, NMEA_FIX, NMEA_FIELD_BAD);
        good = true;
    }
    else
    {
        handle->data.fix        = fix;
        handle->data.satellites = (uint8_t)satellites;
        handle->data.hdop       = (uint16_t)hdop;
        nmea_mark(handle, NMEA_FIX, NMEA_FIELD_GOOD);

        /* With no fix, some receivers still send the last position. */
        good = (fix != 0U);
    }

    if (good)
    {
        height = nmea_value(fields[9], 3U, INT32_MIN, INT32_MAX, &altitude);
    }

    if (height == NMEA_FIELD_GOOD)
    {
        handle->data.altitude = altitude;
    }

    nmea_mark(handle, NMEA_TIME, nmea_time(&handle->data, fields[1]));
    nmea_where(handle, &fields[2], good);
    nmea_mark(handle, NMEA_ALTITUDE, height);
}

/*****************************************************************************************************/
/**
 * @brief The position of a sentence.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     fields  Its four fields, the latitude first.
 * @param[in]     good    false if the sentence says it is not to be used.
 */
static void nmea_where(nmea_t *handle, char *const *fields, bool good)
{
    nmea_field_t found = NMEA_FIELD_EMPTY;

    if (good)
    {
        found = nmea_position(fields, &handle->data.latitude, &handle->data.longitude);
    }

    nmea_mark(handle, NMEA_POSITION, found);
}

/*****************************************************************************************************/
/**
 * @brief The speed and the course of a sentence.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     speed   The speed's field, in knots.
 * @param[in]     course  The course's field.
 * @param[in]     good    false if the sentence says they are not to be used.
 */
static void nmea_motion(nmea_t *handle, const char *speed, const char *course, bool good)
{
    nmea_field_t fast = NMEA_FIELD_EMPTY;
    nmea_field_t way  = NMEA_FIELD_EMPTY;

    if (good)
    {
        fast = nmea_scaled(speed, NMEA_KNOTS, &handle->data.speed);
        way  = nmea_angle(course, &handle->data.course);
    }

    nmea_mark(handle, NMEA_SPEED, fast);
    nmea_mark(handle, NMEA_COURSE, way);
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

#endif /* NMEA_USE_GNSS */

#if NMEA_USE_ACCURACY

/*****************************************************************************************************/
/**
 * @brief GSA: whether the fix is 2D or 3D, and its dilution of precision.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     fields  The sentence's fields.
 */
static void nmea_gsa(nmea_t *handle, char *const *fields)
{
    int32_t      type  = 0;
    int32_t      pdop  = 0;
    int32_t      vdop  = 0;
    nmea_field_t found = nmea_value(fields[2], 0U, 1, 3, &type);

    /* The type is always sent. The others may be left empty without a fix, and
       read as 0. The twelve satellites used come before them. */
    if ((found != NMEA_FIELD_GOOD) ||
        (nmea_value(fields[15], 2U, 0, UINT16_MAX, &pdop) == NMEA_FIELD_BAD) ||
        (nmea_value(fields[17], 2U, 0, UINT16_MAX, &vdop) == NMEA_FIELD_BAD))
    {
        found = NMEA_FIELD_BAD;
    }
    else
    {
        handle->data.fix_type = (uint8_t)type;
        handle->data.pdop     = (uint16_t)pdop;
        handle->data.vdop     = (uint16_t)vdop;
    }

    nmea_mark(handle, NMEA_DOP, found);
}

/*****************************************************************************************************/
/**
 * @brief GST: how far off the position may be.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     fields  The sentence's fields.
 */
static void nmea_gst(nmea_t *handle, char *const *fields)
{
    int32_t      latitude  = 0;
    int32_t      longitude = 0;
    int32_t      altitude  = 0;
    nmea_field_t found     = nmea_both(nmea_value(fields[6], 3U, 0, INT32_MAX, &latitude),
                                       nmea_value(fields[7], 3U, 0, INT32_MAX, &longitude));

    found = nmea_both(found, nmea_value(fields[8], 3U, 0, INT32_MAX, &altitude));

    if (found == NMEA_FIELD_GOOD)
    {
        handle->data.latitude_error  = (uint32_t)latitude;
        handle->data.longitude_error = (uint32_t)longitude;
        handle->data.altitude_error  = (uint32_t)altitude;
    }

    nmea_mark(handle, NMEA_ACCURACY, found);
}

#endif /* NMEA_USE_ACCURACY */

#if NMEA_USE_SATELLITES

/*****************************************************************************************************/
/**
 * @brief GSV: up to four of the satellites of one system in view.
 *
 * They come in a set of sentences for each system, and for each band of it. A
 * satellite is put right in place as it comes, and those gone are dropped once
 * the whole set is in, so the list is never half of one.
 *
 * shortcut: the satellites of a system whose sets stop coming altogether stay
 * in the list. Receivers send a set of none, so it is not looked for.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     fields  The sentence's fields.
 */
static void nmea_gsv(nmea_t *handle, char *const *fields)
{
    /* G and a letter for each system, as GP or GL. BD and QZ are older names for
       GB and GQ. */
    char     system = (fields[0][0] == 'G') ? fields[0][1] : fields[0][0];
    uint32_t count  = handle->priv.fields;
    uint8_t  signal = 0U;
    int32_t  total  = 0;
    int32_t  number = 0;
    uint32_t i;

    /* Four fields, then four for each satellite. One more is the band, from NMEA
       4.11 on. The last satellite's snr may be left out, with its comma. */
    if ((count % 4U) == 1U)
    {
        count--;
        signal = (uint8_t)nmea_hex(fields[count][0]);
    }

    if ((nmea_value(fields[1], 0U, 1, 99, &total) != NMEA_FIELD_GOOD) ||
        (nmea_value(fields[2], 0U, 1, total, &number) != NMEA_FIELD_GOOD))
    {
        handle->data.errors++;
    }
    else
    {
        if (number == 1)
        {
            nmea_set_begins(handle, system, signal);
        }

        for (i = 4U; i < count; i += 4U)
        {
            nmea_satellite(handle, &fields[i], system, signal);
        }

        if (number != (int32_t)handle->priv.next)
        {
            /* One before it was lost, so nobody knows which satellites are gone. */
            handle->priv.next = 0U;
        }
        else if (number < total)
        {
            handle->priv.next++;
        }
        else
        {
            /* With no band named, a set of none is for all of them. */
            handle->priv.next = 0U;
            nmea_set_ends(handle, system, signal, (signal == 0U) && (total == 1) && (count == 4U));
            nmea_mark(handle, NMEA_SATELLITES, NMEA_FIELD_GOOD);
        }
    }
}

/*****************************************************************************************************/
/**
 * @brief The first sentence of a set: none of its satellites has been seen yet.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     system  The set's system.
 * @param[in]     signal  The set's band.
 */
static void nmea_set_begins(nmea_t *handle, char system, uint8_t signal)
{
    uint32_t i;

    for (i = 0U; i < handle->sky.in_view; i++)
    {
        if ((handle->sky.view[i].system == system) && (handle->sky.view[i].signal == signal))
        {
            handle->sky.view[i].seen = false;
        }
    }

    handle->priv.next = 1U;
}

/*****************************************************************************************************/
/**
 * @brief The last sentence of a set: the satellites of it not seen are gone.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     system  The set's system.
 * @param[in]     signal  The set's band.
 * @param[in]     none    The system has no satellite in view, in any band.
 */
static void nmea_set_ends(nmea_t *handle, char system, uint8_t signal, bool none)
{
    uint32_t kept = 0U;
    uint32_t i;

    for (i = 0U; i < handle->sky.in_view; i++)
    {
        const nmea_satellite_t *satellite = &handle->sky.view[i];

        if ((satellite->system != system) ||
            (!none && ((satellite->signal != signal) || satellite->seen)))
        {
            handle->sky.view[kept] = *satellite;
            kept++;
        }
    }

    handle->sky.in_view = (uint8_t)kept;
}

/*****************************************************************************************************/
/**
 * @brief Put one satellite in the list, or put right the one that is there.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     fields  Its four fields: the number, the elevation, the azimuth and the snr.
 * @param[in]     system  Its system.
 * @param[in]     signal  Its band.
 */
static void nmea_satellite(nmea_t *handle, char *const *fields, char system, uint8_t signal)
{
    int32_t      id        = 0;
    int32_t      elevation = 0;
    int32_t      azimuth   = 0;
    int32_t      snr       = 0;
    uint32_t     i         = 0U;
    nmea_field_t found     = nmea_value(fields[0], 0U, 0, UINT16_MAX, &id);

    /* One not tracked has no snr, and one just found has no place yet. Some
       receivers fill the last sentence up with empty ones. */
    if ((found == NMEA_FIELD_BAD) ||
        (nmea_value(fields[1], 0U, -90, 90, &elevation) == NMEA_FIELD_BAD) ||
        (nmea_value(fields[2], 0U, 0, 360, &azimuth) == NMEA_FIELD_BAD) ||
        (nmea_value(fields[3], 0U, 0, 99, &snr) == NMEA_FIELD_BAD))
    {
        handle->data.errors++;
    }
    else if (found == NMEA_FIELD_GOOD)
    {
        while ((i < handle->sky.in_view) &&
               ((handle->sky.view[i].id != (uint16_t)id) || (handle->sky.view[i].system != system) ||
                (handle->sky.view[i].signal != signal)))
        {
            i++;
        }

        /* With the list full, one more is left out. */
        if (i < NMEA_SATELLITES_MAX)
        {
            handle->sky.view[i].id        = (uint16_t)id;
            handle->sky.view[i].azimuth   = (uint16_t)azimuth;
            handle->sky.view[i].elevation = (int8_t)elevation;
            handle->sky.view[i].snr       = (uint8_t)snr;
            handle->sky.view[i].system    = system;
            handle->sky.view[i].signal    = signal;
            handle->sky.view[i].seen      = true;

            if (i == handle->sky.in_view)
            {
                handle->sky.in_view++;
            }
        }
    }
    else
    {
        /* An empty one. */
    }
}

#endif /* NMEA_USE_SATELLITES */

#if NMEA_USE_HEADING

/*****************************************************************************************************/
/**
 * @brief HDT and THS: the true heading.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     fields  The sentence's fields.
 */
static void nmea_hdt(nmea_t *handle, char *const *fields)
{
    nmea_field_t found = NMEA_FIELD_EMPTY;

    /* THS has its mode there, and V says the heading is not to be used. HDT has
       a T. */
    if (strcmp(fields[2], "V") != 0)
    {
        found = nmea_angle(fields[1], &handle->data.heading_true);
    }

    nmea_mark(handle, NMEA_HEADING_TRUE, found);
}

/*****************************************************************************************************/
/**
 * @brief HDM: the magnetic heading.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     fields  The sentence's fields.
 */
static void nmea_hdm(nmea_t *handle, char *const *fields)
{
    nmea_mark(handle, NMEA_HEADING_MAGNETIC,
              nmea_angle(fields[1], &handle->data.heading_magnetic));
}

/*****************************************************************************************************/
/**
 * @brief HDG: the magnetic heading, and the variation.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     fields  The sentence's fields.
 */
static void nmea_hdg(nmea_t *handle, char *const *fields)
{
    uint16_t     heading   = 0U;
    int16_t      deviation = 0;
    nmea_field_t found     = nmea_angle(fields[1], &heading);

    /* The heading is the sensor's own. The deviation, what the boat's iron does
       to it, is empty from one that does not know it, and reads as 0. */
    if ((found == NMEA_FIELD_GOOD) && (nmea_east(&fields[2], &deviation) == NMEA_FIELD_BAD))
    {
        found = NMEA_FIELD_BAD;
    }

    if (found == NMEA_FIELD_GOOD)
    {
        handle->data.heading_magnetic =
            (uint16_t)(((int32_t)heading + deviation + NMEA_CIRCLE) % NMEA_CIRCLE);
    }

    nmea_mark(handle, NMEA_HEADING_MAGNETIC, found);
    nmea_mark(handle, NMEA_VARIATION, nmea_east(&fields[4], &handle->data.variation));
}

/*****************************************************************************************************/
/**
 * @brief ROT: the rate of turn.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     fields  The sentence's fields.
 */
static void nmea_rot(nmea_t *handle, char *const *fields)
{
    int32_t      turn  = 0;
    nmea_field_t found = NMEA_FIELD_EMPTY;

    if (strcmp(fields[2], "A") == 0)
    {
        found = nmea_value(fields[1], 2U, INT32_MIN, INT32_MAX, &turn);
    }

    if (found == NMEA_FIELD_GOOD)
    {
        handle->data.turn = turn;
    }

    nmea_mark(handle, NMEA_TURN, found);
}

/*****************************************************************************************************/
/**
 * @brief RSA: the rudder's angle, the starboard one's where there are two.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     fields  The sentence's fields.
 */
static void nmea_rsa(nmea_t *handle, char *const *fields)
{
    nmea_field_t found = NMEA_FIELD_EMPTY;

    if (strcmp(fields[2], "A") == 0)
    {
        found = nmea_small(fields[1], &handle->data.rudder);
    }

    nmea_mark(handle, NMEA_RUDDER, found);
}

/*****************************************************************************************************/
/**
 * @brief Read an angle to the east or the west of north, up to 180 degrees.
 *
 * @param[in]  fields  Two fields: the angle, and E or W.
 * @param[out] value   Hundredths of a degree, east positive. Changes only if it is GOOD.
 * @return How the fields read.
 */
static nmea_field_t nmea_east(char *const *fields, int16_t *value)
{
    int32_t      angle = 0;
    nmea_field_t found = nmea_value(fields[0], 2U, 0, NMEA_CIRCLE / 2, &angle);

    if (found != NMEA_FIELD_GOOD)
    {
        /* No angle to turn either way. */
    }
    else if (strcmp(fields[1], "E") == 0)
    {
        *value = (int16_t)angle;
    }
    else if (strcmp(fields[1], "W") == 0)
    {
        *value = (int16_t)-angle;
    }
    else
    {
        found = NMEA_FIELD_BAD;
    }

    return found;
}

#endif /* NMEA_USE_HEADING */

#if NMEA_USE_WATER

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
 * @brief DBT: the depth under the transducer, without its offset.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     fields  The sentence's fields.
 */
static void nmea_dbt(nmea_t *handle, char *const *fields)
{
    /* In feet, in metres and in fathoms. A sounder that sends only some of them
       sends the metres. */
    nmea_mark(handle, NMEA_DEPTH, nmea_scaled(fields[3], NMEA_SAME, &handle->data.depth));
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
    nmea_mark(handle, NMEA_WATER_TEMPERATURE,
              nmea_small(fields[1], &handle->data.water_temperature));
}

/*****************************************************************************************************/
/**
 * @brief VHW: the speed through the water. Its headings are the compass's, and left to it.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     fields  The sentence's fields.
 */
static void nmea_vhw(nmea_t *handle, char *const *fields)
{
    nmea_mark(handle, NMEA_WATER_SPEED,
              nmea_scaled(fields[5], NMEA_KNOTS, &handle->data.water_speed));
}

/*****************************************************************************************************/
/**
 * @brief VLW: the distance through the water, over all and since the log's reset.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     fields  The sentence's fields.
 */
static void nmea_vlw(nmea_t *handle, char *const *fields)
{
    nmea_mark(handle, NMEA_WATER_DISTANCE,
              nmea_scaled(fields[1], NMEA_MILES, &handle->data.water_distance));
    nmea_mark(handle, NMEA_WATER_TRIP,
              nmea_scaled(fields[3], NMEA_MILES, &handle->data.water_trip));
}

#endif /* NMEA_USE_WATER */

#if NMEA_USE_WIND

/*****************************************************************************************************/
/**
 * @brief MWV: the wind from the bow, as it is felt or less the boat's own speed.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     fields  The sentence's fields.
 */
static void nmea_mwv(nmea_t *handle, char *const *fields)
{
    /* V, void, says it is not to be used. */
    bool good = (strcmp(fields[5], "A") == 0);

    if (strcmp(fields[2], "R") == 0)
    {
        nmea_wind(handle, NMEA_WIND_APPARENT, &handle->data.wind_apparent, &fields[3], fields[1],
                  good);
    }
    else if (strcmp(fields[2], "T") == 0)
    {
        nmea_wind(handle, NMEA_WIND_TRUE, &handle->data.wind_true, &fields[3], fields[1], good);
    }
    else
    {
        /* Neither, so it is no wind anyone can name. */
        handle->data.errors++;
    }
}

/*****************************************************************************************************/
/**
 * @brief MWD: the wind from true north.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     fields  The sentence's fields.
 */
static void nmea_mwd(nmea_t *handle, char *const *fields)
{
    nmea_wind(handle, NMEA_WIND_GROUND, &handle->data.wind_ground, &fields[5], fields[1], true);
}

/*****************************************************************************************************/
/**
 * @brief Read a wind.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     bit     The wind's NMEA_ bit.
 * @param[out]    wind    Where it goes in the handle.
 * @param[in]     fields  Two fields: the speed and its unit.
 * @param[in]     angle   The angle's field.
 * @param[in]     good    false if the sentence says it is not to be used.
 */
static void nmea_wind(nmea_t *handle, uint32_t bit, nmea_wind_t *wind, char *const *fields,
                      const char *angle, bool good)
{
    nmea_wind_t  value = { 0U, 0U };
    nmea_field_t found = NMEA_FIELD_EMPTY;

    if (good)
    {
        switch (fields[1][0])
        {
            case 'N':
                found = nmea_scaled(fields[0], NMEA_KNOTS, &value.speed);
                break;

            case 'M':
                found = nmea_scaled(fields[0], NMEA_SAME, &value.speed);
                break;

            case 'K':
                found = nmea_scaled(fields[0], NMEA_KMH, &value.speed);
                break;

            case 'S':
                found = nmea_scaled(fields[0], NMEA_MPH, &value.speed);
                break;

            default:
                /* A number with no unit is not a speed. */
                found = (fields[0][0] == '\0') ? NMEA_FIELD_EMPTY : NMEA_FIELD_BAD;
                break;
        }

        found = nmea_both(found, nmea_angle(angle, &value.angle));
    }

    if (found == NMEA_FIELD_GOOD)
    {
        *wind = value;
    }

    nmea_mark(handle, bit, found);
}

#endif /* NMEA_USE_WIND */

#if NMEA_USE_WEATHER

/*****************************************************************************************************/
/**
 * @brief MDA: the air's pressure, temperature, humidity and dew point.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     fields  The sentence's fields.
 */
static void nmea_mda(nmea_t *handle, char *const *fields)
{
    int32_t      bar      = 0;
    int32_t      percent  = 0;
    nmea_field_t pressure = nmea_value(fields[3], 5U, 0, INT32_MAX, &bar);
    nmea_field_t humidity = nmea_value(fields[9], 2U, 0, 10000, &percent);

    if (pressure == NMEA_FIELD_GOOD)
    {
        /* A bar is 100000 Pa, so its five places are Pa. */
        handle->data.pressure = (uint32_t)bar;
    }

    if (humidity == NMEA_FIELD_GOOD)
    {
        handle->data.humidity = (uint16_t)percent;
    }

    nmea_mark(handle, NMEA_PRESSURE, pressure);
    nmea_mark(handle, NMEA_HUMIDITY, humidity);
    nmea_mark(handle, NMEA_AIR_TEMPERATURE, nmea_small(fields[5], &handle->data.air_temperature));
    nmea_mark(handle, NMEA_DEW_POINT, nmea_small(fields[11], &handle->data.dew_point));
}

#endif /* NMEA_USE_WEATHER */

#if NMEA_USE_ROUTE

/*****************************************************************************************************/
/**
 * @brief RMB: how far off the route, and the way to the next waypoint.
 *
 * @param[in,out] handle  The receiver.
 * @param[in]     fields  The sentence's fields.
 */
static void nmea_rmb(nmea_t *handle, char *const *fields)
{
    nmea_field_t track     = NMEA_FIELD_EMPTY;
    nmea_field_t point     = NMEA_FIELD_EMPTY;
    uint32_t     off       = 0U;
    uint32_t     distance  = 0U;
    uint32_t     speed     = 0U;
    int32_t      latitude  = 0;
    int32_t      longitude = 0;
    uint16_t     bearing   = 0U;
    bool         left      = (strcmp(fields[3], "L") == 0);
    bool         away      = (fields[12][0] == '-');

    /* A is on a route. V, void, says the rest is not to be used. */
    if (strcmp(fields[1], "A") == 0)
    {
        track = nmea_scaled(fields[2], NMEA_MILES, &off);

        if ((track == NMEA_FIELD_GOOD) && !left && (strcmp(fields[3], "R") != 0))
        {
            track = NMEA_FIELD_BAD;
        }

        point = nmea_both(nmea_position(&fields[6], &latitude, &longitude),
                          nmea_scaled(fields[10], NMEA_MILES, &distance));
        point = nmea_both(point, nmea_angle(fields[11], &bearing));

        /* The speed may be left empty, and reads as 0. */
        if (nmea_scaled(&fields[12][away ? 1 : 0], NMEA_KNOTS, &speed) == NMEA_FIELD_BAD)
        {
            point = NMEA_FIELD_BAD;
        }
    }

    if (track == NMEA_FIELD_GOOD)
    {
        handle->data.cross_track = left ? -(int32_t)off : (int32_t)off;
    }

    if (point == NMEA_FIELD_GOOD)
    {
        handle->data.waypoint_latitude  = latitude;
        handle->data.waypoint_longitude = longitude;
        handle->data.waypoint_distance  = distance;
        handle->data.waypoint_bearing   = bearing;
        handle->data.waypoint_speed     = away ? -(int32_t)speed : (int32_t)speed;
        handle->data.waypoint_arrived   = (strcmp(fields[13], "A") == 0);
    }

    nmea_mark(handle, NMEA_CROSS_TRACK, track);
    nmea_mark(handle, NMEA_WAYPOINT, point);
}

#endif /* NMEA_USE_ROUTE */

#if NMEA_USE_GNSS || NMEA_USE_ROUTE

/*****************************************************************************************************/
/**
 * @brief Read a latitude and a longitude, with their hemispheres.
 *
 * @param[in]  fields     Four fields: latitude, N or S, longitude, E or W.
 * @param[out] latitude   1e-7 degrees, north positive. Changes only if all four are GOOD.
 * @param[out] longitude  1e-7 degrees, east positive. The same.
 * @return EMPTY with neither, GOOD with both, BAD if any of the four does not read.
 */
static nmea_field_t nmea_position(char *const *fields, int32_t *latitude, int32_t *longitude)
{
    nmea_field_t found = NMEA_FIELD_EMPTY;
    int32_t      up    = 0;
    int32_t      along = 0;
    char         north = fields[1][0];
    char         east  = fields[3][0];

    if ((fields[0][0] != '\0') || (fields[2][0] != '\0'))
    {
        found = NMEA_FIELD_BAD;

        if (nmea_degrees(fields[0], 90, &up) && nmea_degrees(fields[2], 180, &along) &&
            ((north == 'N') || (north == 'S')) && ((east == 'E') || (east == 'W')))
        {
            *latitude  = (north == 'S') ? -up : up;
            *longitude = (east == 'W') ? -along : along;
            found      = NMEA_FIELD_GOOD;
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

#endif /* NMEA_USE_GNSS || NMEA_USE_ROUTE */

#if NMEA_USE_GNSS || NMEA_USE_HEADING || NMEA_USE_WIND || NMEA_USE_ROUTE

/*****************************************************************************************************/
/**
 * @brief Read an angle of the circle.
 *
 * @param[in]  field  The text, in degrees.
 * @param[out] angle  Hundredths of a degree. Changes only if it is GOOD.
 * @return How the field read.
 */
static nmea_field_t nmea_angle(const char *field, uint16_t *angle)
{
    int32_t      value = 0;
    nmea_field_t found = nmea_value(field, 2U, 0, NMEA_CIRCLE, &value);

    if (found == NMEA_FIELD_GOOD)
    {
        *angle = (uint16_t)value;
    }

    return found;
}

#endif

#if NMEA_USE_HEADING || NMEA_USE_WATER || NMEA_USE_WEATHER

/*****************************************************************************************************/
/**
 * @brief Read a number kept in hundredths that may be below 0, such as a temperature.
 *
 * @param[in]  field  The text.
 * @param[out] value  Hundredths. Changes only if it is GOOD.
 * @return How the field read.
 */
static nmea_field_t nmea_small(const char *field, int16_t *value)
{
    int32_t      number = 0;
    nmea_field_t found  = nmea_value(field, 2U, INT16_MIN, INT16_MAX, &number);

    if (found == NMEA_FIELD_GOOD)
    {
        *value = (int16_t)number;
    }

    return found;
}

#endif

#if NMEA_USE_GNSS || NMEA_USE_WATER || NMEA_USE_WIND || NMEA_USE_ROUTE

/*****************************************************************************************************/
/**
 * @brief Read a number in one unit as a whole number of another.
 *
 * @param[in]  field  The text.
 * @param[in]  times  What a thousandth of its unit is in the other: times over parts.
 * @param[in]  parts  The same.
 * @param[out] value  The number, rounded to the nearest. Changes only if it is GOOD.
 * @return How the field read. A number below 0 is BAD.
 */
static nmea_field_t nmea_scaled(const char *field, uint32_t times, uint32_t parts, uint32_t *value)
{
    int32_t      number = 0;
    nmea_field_t found  = nmea_value(field, 3U, 0, NMEA_SCALED_MAX, &number);

    if (found == NMEA_FIELD_GOOD)
    {
        /* The whole parts first, and what is left of one after, so that no
           product is past 32 bits. */
        *value = (((uint32_t)number / parts) * times) +
                 (((((uint32_t)number % parts) * times) + (parts / 2U)) / parts);
    }

    return found;
}

#endif

#if NMEA_USE_GNSS || NMEA_USE_ACCURACY || NMEA_USE_WIND || NMEA_USE_ROUTE

/*****************************************************************************************************/
/**
 * @brief How two fields read that are of use only together.
 *
 * @param[in] first   How the one read.
 * @param[in] second  How the other did.
 * @return BAD if either is, GOOD if both are, and EMPTY if one is missing.
 */
static nmea_field_t nmea_both(nmea_field_t first, nmea_field_t second)
{
    nmea_field_t found = NMEA_FIELD_EMPTY;

    if ((first == NMEA_FIELD_BAD) || (second == NMEA_FIELD_BAD))
    {
        found = NMEA_FIELD_BAD;
    }
    else if (first == second)
    {
        found = first;
    }
    else
    {
        /* Half of it, which is of no use. */
    }

    return found;
}

#endif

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
        handle->priv.fresh |= bit;
    }
    else if (found == NMEA_FIELD_EMPTY)
    {
        handle->data.valid &= ~bit;
        handle->priv.fresh |= bit;
    }
    else
    {
        /* The value is left as it was. The rest of the sentence still counts. */
        handle->data.errors++;
    }
}
