/**
 * @file        nmea_version.h
 * @brief       The version of nmea, written by libNIMA from libnima.yml.
 *
 * Change version: in libnima.yml, not this file. libNIMA writes it again on every
 * install, and its editor whenever it saves libnima.yml.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef NMEA_VERSION_H
#define NMEA_VERSION_H

#define NMEA_VERSION_MAJOR      3
#define NMEA_VERSION_MINOR      0
#define NMEA_VERSION_PATCH      0

/** The version as one number, for #if NMEA_VERSION >= NMEA_VERSION_OF(1, 2, 0). */
#define NMEA_VERSION_OF(major, minor, patch)  ((major) * 65536UL + (minor) * 256UL + (patch))
#define NMEA_VERSION            NMEA_VERSION_OF(NMEA_VERSION_MAJOR, NMEA_VERSION_MINOR, NMEA_VERSION_PATCH)

/** The version as text, such as "1.2.0", made from the three numbers. */
#define NMEA_VERSION_STRING     NMEA_VERSION_TEXT(NMEA_VERSION_MAJOR) "." \
                                NMEA_VERSION_TEXT(NMEA_VERSION_MINOR) "." \
                                NMEA_VERSION_TEXT(NMEA_VERSION_PATCH)
#define NMEA_VERSION_TEXT(x)    NMEA_VERSION_TEXT_(x)
#define NMEA_VERSION_TEXT_(x)   #x

#endif /* NMEA_VERSION_H */
