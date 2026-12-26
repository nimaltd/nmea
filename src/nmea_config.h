/**
 * @file        nmea_config.h
 * @brief       Build time configuration for the nmea library.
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
 *
 * @note        Your settings go between the USER CODE markers. The installer
 *              replaces the rest of this file on every update and keeps what
 *              is between them, so a setting you changed is never lost.
 */

#ifndef NMEA_CONFIG_H
#define NMEA_CONFIG_H

/*
 * ****************************************************************************************************
 * Configuration
 * ****************************************************************************************************
*/

/* USER CODE BEGIN NMEA_CONFIGURATION */

/* What nmea reads: 1 for what your project needs, 0 for the rest. A group set
   to 0 takes no flash and no RAM. Its members and its NMEA_ bits are gone too,
   so code that still uses one does not compile. */

/* GGA, GNS, RMC, GLL, VTG and ZDA: the time, the date, the position, the
   altitude, the fix, the speed and the course. */
#define NMEA_USE_GNSS           1

/* GSA and GST: whether the fix is 2D or 3D, its PDOP and VDOP, and how far off
   the position may be. */
#define NMEA_USE_ACCURACY       0

/* GSV: every satellite in view, with where it is in the sky and how strong. */
#define NMEA_USE_SATELLITES     0

/* HDT, THS, HDM, HDG, ROT and RSA: the heading, true and magnetic, the
   variation, the rate of turn and the rudder. */
#define NMEA_USE_HEADING        1

/* DPT, DBT, MTW, VHW and VLW: the depth, the water's temperature, the speed
   through it and the distance. */
#define NMEA_USE_WATER          1

/* MWV and MWD: the wind. */
#define NMEA_USE_WIND           0

/* MDA: the air's pressure, temperature, humidity and dew point. */
#define NMEA_USE_WEATHER        0

/* RMB: the way to a waypoint, from a plotter to an autopilot. */
#define NMEA_USE_ROUTE          0

/* The most satellites kept with NMEA_USE_SATELLITES, 10 bytes of RAM each, 1 to
   255. A receiver of GPS alone sees up to 16, one of every system about 40, and
   one of two bands sends each twice. Those past it are left out. */
#define NMEA_SATELLITES_MAX     32

/* USER CODE END NMEA_CONFIGURATION */

#endif /* NMEA_CONFIG_H */
