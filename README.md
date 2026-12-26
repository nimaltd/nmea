# 🛰️ nmea

[![CI](https://github.com/nimaltd/nmea/actions/workflows/ci.yml/badge.svg)](https://github.com/nimaltd/nmea/actions/workflows/ci.yml)
[![Stars](https://img.shields.io/github/stars/nimaltd/nmea?style=social)](https://github.com/nimaltd/nmea)
[![License](https://img.shields.io/badge/license-Apache--2.0-blue)](LICENSE.md)

An NMEA 0183 receiver for GPS modules, compasses, echo sounders, wind and weather instruments, written in C for the STM32 HAL.

The UART's DMA takes every byte, and its idle line interrupt says how far it got. One call in your main loop reads the sentences that came and hands you the values: position, altitude, time, date, speed, course, satellites, heading, depth, water, wind, weather and the way to a waypoint. You choose which of them your project needs, and the rest takes no memory. It works on any STM32 family, bare metal or with any RTOS.

---

## ✨ What you get

- The CPU does nothing for each byte. The DMA writes them, and the interrupt only
  notes how far it got, so it takes the same short time for 10 bytes or 500
- The sentences are read in `nmea_read()`, in your loop or your thread, never
  in the interrupt
- 24 sentences in eight groups, from any talker: GP, GN, GL, GA, HE, HC, SD, WI
  and the rest
- `nmea_config.h` turns each group on or off. One that is off takes no flash and
  no RAM, and an update keeps your choice
- Every checksum is checked. A sentence that fails is dropped whole, and a field
  that does not read drops that one value, never a wrong number
- Whole numbers, no floating point: the position in 1e-7 degrees, about a
  centimetre, the altitude and the depth in millimetres
- `nmea_read()` says which values came, and `valid` which ones hold a value now.
  A fix that is lost takes the position away, rather than leaving the last one
- A circular DMA or a normal one. Noise on the line stops the HAL's reception,
  and `nmea_read()` starts it again
- No `malloc`, and nothing to set for an RTOS
- Small: 3.1 KB of flash on a Cortex-M0 and 172 bytes of RAM for a GPS alone,
  3.9 KB and 208 bytes as it ships, and 5.6 KB with every group. The flash has
  the C library's calls in it, and the memory you give the DMA comes on top
- Unit tested on every commit, over a UART and a DMA of the tests' own that give
  the events the HAL gives, circular and not

---

## 📁 Layout

```
src/    nmea.h, nmea.c, nmea_config.h, nmea_version.h
test/   host unit tests, run on a PC
```

Installed into a project, the code keeps its `src/` folder, with your `nmea_config.h` beside `nmea.h`, and the README, changelog and licence files around it. There is no `test/`: the section below about the tests refers to this repository, not to an installed copy.

`nmea_version.h` is for code that needs to know the version: `#if NMEA_VERSION >= NMEA_VERSION_OF(3, 0, 0)`, or `NMEA_VERSION_STRING` to print it.

---

## ⚙️ Installing it

[libNIMA](https://github.com/nimaltd/libNIMA) copies the library into your project, `nmea_config.h` included, and adds it to your CMake, STM32CubeIDE, Keil, IAR or Makefile project for you. Your project file is backed up first.

Get it once per machine from [its releases page](https://github.com/nimaltd/libNIMA/releases/latest): the installer for Windows, macOS or Linux, which puts the `libnima` command on your PATH as well.

Then, from the root of your STM32 project:

```bash
libnima nimaltd/nmea
```

### From a downloaded zip

Downloaded this repository with **Code**, **Download ZIP**? Give libNIMA the zip in place of `nimaltd/nmea`, with no need to unpack it:

```bash
libnima D:/Downloads/nmea-main.zip
```

Only the files the library needs are copied into your project, and the zip is left alone. An unpacked folder works the same way. [libNIMA's README](https://github.com/nimaltd/libNIMA#using-it) has every option, and how to install on a machine with no internet at all.

### Updating, and pinning a version

Run the same command again. Every file is replaced, and your settings in `nmea_config.h` are kept: whatever is between `USER CODE BEGIN NMEA_CONFIGURATION` and `USER CODE END NMEA_CONFIGURATION`. Anything you changed outside those lines is set back, so keep your settings between them.

By default you get the newest code on `main`. To hold a project on one version, add `--ref` with a commit:

```bash
libnima nimaltd/nmea --ref 27344aa
```

### Or copy the files in by hand

1. Copy `src/nmea.h`, `src/nmea_config.h` and `src/nmea_version.h` into your project's `Core/Inc`
2. Copy `src/nmea.c` into your project's `Core/Src`

### Or add the whole repository to a CMake build

If you keep this repository as a submodule rather than installing it:

```cmake
add_subdirectory(nmea)
target_link_libraries(${CMAKE_PROJECT_NAME} nimaltd::nmea)
```

`target_link_libraries` has no `PRIVATE` on purpose. CubeMX links your application without one, and CMake refuses to mix the two forms on one target.

The target is INTERFACE, the same kind `libnima` writes: the sources compile as part of your own target, so they find `main.h` and the HAL with your include paths and defines.

---

## 🔌 Wiring and CubeMX

| Module pin | Goes to |
|---|---|
| TX | The UART's RX pin |
| RX | The UART's TX pin, only if you send it settings |
| GND | Ground |
| VCC | 3.3 V or 5 V, as the module's maker says |

A GPS module sends on its own as soon as it has power, most at 9600 baud, once a second. Compasses and echo sounders often use 4800, and RS-422 or RS-232 on their cable: those need a level converter before the STM32's pin.

In CubeMX:

1. The UART: **Mode Asynchronous**, the module's baud rate, **8 Bits**, **None** parity, **1** stop bit
2. **DMA Settings**, **Add**, the UART's **RX**: **Mode Circular**. Normal works too
3. **NVIC Settings**: tick the UART's **global interrupt**. The idle line event comes through it

On an F7 or H7 with the data cache on, the DMA and the CPU can see different copies of the memory. Keep the memory you give `nmea_init()` where the cache does not reach, or turn the cache off. On an H7, DMA1 and DMA2 cannot reach the DTCM RAM at `0x20000000`, so keep it in AXI SRAM at `0x24000000` or higher.

---

## 🚀 Getting started

A GPS module on USART1. This is the whole program:

```c
#include "nmea.h"

nmea_t  gps;
uint8_t gps_memory[256];

int main(void)
{
    nmea_data_t fix;
    uint32_t    came;

    /* ... HAL init, MX_GPIO_Init(), MX_DMA_Init(), MX_USART1_UART_Init() ... */

    nmea_init(&gps, &huart1, gps_memory, sizeof(gps_memory));

    while (1)
    {
        came = nmea_read(&gps, &fix);

        if (((came & NMEA_POSITION) != 0U) && ((fix.valid & NMEA_POSITION) != 0U))
        {
            show(fix.latitude, fix.longitude);   /* 481173000 is 48.1173000 degrees */
        }

        /* The rest of your program. */
    }
}

/* CubeMX's HAL calls this for every UART with an event. One line hands on
   USART1's. */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart == &huart1)
    {
        nmea_irq(&gps, Size);
    }
}
```

`nmea_read()` returns the bits of the values that came since the last call, and `fix.valid` has the bits of those that hold a value. They differ when a value comes empty: a GPS that loses its fix sends a GGA with no position, and `NMEA_POSITION` is then in what came, and not in `valid`. The value itself stays the last one, if you want it.

`nmea_init()` returns `NMEA_ERR_NONE` when it worked, which is 0. So check for it by name: `if (nmea_init(...))` would mean "if it failed".

### How big a memory

The DMA writes into the memory round and round, and `nmea_read()` must come before it has gone all the way round. A UART at 9600 baud brings 960 bytes a second, so 256 bytes are a quarter of a second:

| Baud | Bytes a second | 256 bytes last |
|---|---|---|
| 4800 | 480 | 530 ms |
| 9600 | 960 | 260 ms |
| 38400 | 3840 | 66 ms |
| 115200 | 11520 | 22 ms |

Call `nmea_read()` at least twice as often as that, or give it more memory. A late call loses sentences, never values: the bytes written over break a checksum, the sentence is dropped, and `errors` counts it. A count that keeps rising is the sign.

### What to read

`nmea_config.h` has a setting for each group of sentences, between its USER CODE markers. Set those your project needs to 1 and the rest to 0:

| Setting | As it ships | Sentences | Flash | RAM |
|---|---|---|---|---|
| `NMEA_USE_GNSS` | 1 | GGA, GNS, RMC, GLL, VTG, ZDA | 1310 | 36 |
| `NMEA_USE_ACCURACY` | 0 | GSA, GST | 270 | 16 |
| `NMEA_USE_SATELLITES` | 0 | GSV | 580 | 4, and 10 for each satellite |
| `NMEA_USE_HEADING` | 1 | HDT, THS, HDM, HDG, ROT, RSA | 500 | 12 |
| `NMEA_USE_WATER` | 1 | DPT, DBT, MTW, VHW, VLW | 320 | 24 |
| `NMEA_USE_WIND` | 0 | MWV, MWD | 360 | 24 |
| `NMEA_USE_WEATHER` | 0 | MDA | 140 | 12 |
| `NMEA_USE_ROUTE` | 0 | RMB | 380 | 24 |

The flash is in bytes, on a Cortex-M0: what the group adds to the ones that ship. The RAM is in bytes for each `nmea_t`, and all but the satellites' again for each `nmea_data_t` of yours.

A group that is off is not compiled at all. Its members are not in `nmea_data_t` and its bits are not defined, so code that still uses one stops the build and names it. Nothing reads as 0 without a word.

### The values

| Member | Unit | Bit | From |
|---|---|---|---|
| **GNSS** | | | |
| `hour`, `minute`, `second`, `millisecond` | UTC | `NMEA_TIME` | GGA, GNS, RMC, GLL, ZDA |
| `day`, `month`, `year` | UTC, 1980 to 2079 | `NMEA_DATE` | RMC, ZDA |
| `latitude`, `longitude` | 1e-7 degrees, north and east positive | `NMEA_POSITION` | GGA, GNS, RMC, GLL |
| `altitude` | mm above mean sea level | `NMEA_ALTITUDE` | GGA, GNS |
| `fix`, `satellites`, `hdop` | 0 none, 1 GPS, 2 DGPS, 4 RTK, 5 RTK float; count; hundredths | `NMEA_FIX` | GGA, GNS |
| `speed` | mm/s over ground | `NMEA_SPEED` | RMC, VTG |
| `course` | hundredths of a degree from true north | `NMEA_COURSE` | RMC, VTG |
| **Accuracy** | | | |
| `fix_type`, `pdop`, `vdop` | 1 none, 2 is 2D, 3 is 3D; hundredths | `NMEA_DOP` | GSA |
| `latitude_error`, `longitude_error`, `altitude_error` | mm, one standard deviation | `NMEA_ACCURACY` | GST |
| **Heading** | | | |
| `heading_true` | hundredths of a degree | `NMEA_HEADING_TRUE` | HDT, THS |
| `heading_magnetic` | hundredths of a degree, with HDG's deviation in it | `NMEA_HEADING_MAGNETIC` | HDM, HDG |
| `variation` | hundredths of a degree, east positive: add it to the magnetic heading for the true one | `NMEA_VARIATION` | HDG |
| `turn` | hundredths of a degree a minute, + to starboard | `NMEA_TURN` | ROT |
| `rudder` | hundredths of a degree, + turns to starboard | `NMEA_RUDDER` | RSA |
| **Water** | | | |
| `depth`, `depth_offset` | mm below the transducer; mm, + to the waterline, - to the keel | `NMEA_DEPTH` | DPT, and DBT with no offset |
| `water_temperature` | hundredths of a degree Celsius | `NMEA_WATER_TEMPERATURE` | MTW |
| `water_speed` | mm/s through the water | `NMEA_WATER_SPEED` | VHW |
| `water_distance`, `water_trip` | m through the water, over all and since the log's reset | `NMEA_WATER_DISTANCE`, `NMEA_WATER_TRIP` | VLW |
| **Wind** | | | |
| `wind_apparent` | `speed` in mm/s, `angle` in hundredths of a degree from the bow, as felt on board | `NMEA_WIND_APPARENT` | MWV |
| `wind_true` | the same, less the boat's own speed | `NMEA_WIND_TRUE` | MWV |
| `wind_ground` | the same, from true north: where it blows from | `NMEA_WIND_GROUND` | MWD |
| **Weather** | | | |
| `pressure` | Pa | `NMEA_PRESSURE` | MDA |
| `air_temperature`, `dew_point` | hundredths of a degree Celsius | `NMEA_AIR_TEMPERATURE`, `NMEA_DEW_POINT` | MDA |
| `humidity` | hundredths of a percent | `NMEA_HUMIDITY` | MDA |
| **Route** | | | |
| `cross_track` | m off the route, + steer right, - steer left | `NMEA_CROSS_TRACK` | RMB |
| `waypoint_latitude`, `waypoint_longitude`, `waypoint_distance`, `waypoint_bearing`, `waypoint_speed`, `waypoint_arrived` | 1e-7 degrees; m; hundredths of a degree; mm/s towards it; `true` inside its circle | `NMEA_WAYPOINT` | RMB |

Where two sentences bring the same value, the last one to come counts.

To print a position without floating point:

```c
long lat = fix.latitude;

printf("%s%ld.%07ld\n", (lat < 0) ? "-" : "", labs(lat) / 10000000, labs(lat) % 10000000);
```

`speed * 36 / 10000` is km/h, and `speed * 900 / 463000` is knots.

### The satellites in view

With `NMEA_USE_SATELLITES` at 1, the satellites are in the handle, in `sky`, and not in `nmea_data_t`, so that no call copies them. `NMEA_SATELLITES` says a whole set of a system has come:

```c
if ((nmea_read(&gps, &fix) & NMEA_SATELLITES) != 0U)
{
    for (i = 0U; i < gps.sky.in_view; i++)
    {
        /* system is P for GPS, L for GLONASS, A for Galileo, B for BeiDou. */
        show_satellite(gps.sky.view[i].system, gps.sky.view[i].id, gps.sky.view[i].elevation,
                       gps.sky.view[i].azimuth, gps.sky.view[i].snr);
    }
}
```

`snr` is in dB, and 0 is a satellite the receiver does not hear. A receiver of two bands sends each satellite once for each, and `signal` has the band's number. Read `gps.sky.view` from the thread that calls `nmea_read()`.

`NMEA_SATELLITES_MAX` in `nmea_config.h` is how many are kept, 32 as it ships, at 10 bytes each. Those past it are left out.

### Several receivers

One handle and one memory each, and one callback for all of them:

```c
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart == &huart1)
    {
        nmea_irq(&gps, Size);
    }
    else if (huart == &huart2)
    {
        nmea_irq(&sounder, Size);
    }
}
```

### With an RTOS

There is nothing to set. Call `nmea_init()` and `nmea_read()` from one thread, and `nmea_read()` as often as [How big a memory](#how-big-a-memory) says, with your RTOS's own sleep between:

```c
void gps_thread(void *argument)
{
    nmea_init(&gps, &huart1, gps_memory, sizeof(gps_memory));

    for (;;)
    {
        if ((nmea_read(&gps, &fix) & NMEA_POSITION) != 0U)
        {
            /* Hand fix on to the threads that want it, with a queue. */
        }

        osDelay(100);
    }
}
```

The interrupt touches nothing but where the DMA has written to, so it needs no lock and calls nothing of the RTOS.

---

## 🧰 API

| Function | What it does |
|---|---|
| `nmea_err_t nmea_init(nmea_t *handle, UART_HandleTypeDef *huart, uint8_t *memory, uint16_t size)` | Start receiving on a UART, by DMA into memory |
| `uint32_t nmea_read(nmea_t *handle, nmea_data_t *data)` | Read the sentences that came, copy the values into `data`, and return the bits of those that came |
| `void nmea_irq(nmea_t *handle, uint16_t size)` | Hand on the UART's event, from `HAL_UARTEx_RxEventCallback()` |

`memory` must stay for as long as the receiver runs, as a global does, and be at least `NMEA_SIZE_MIN`, 16 bytes. `nmea_init()` may be called again on a handle that runs, and starts it afresh. `nmea_read()` and `nmea_init()` may not be called from an interrupt.

What an `nmea_t` holds for you to read:

| Member | Is |
|---|---|
| `data.sentences` | Sentences with a good checksum, of any kind, read or not |
| `data.errors` | Sentences dropped for a bad checksum, cut short or too long, and values dropped for not reading |

| Error | Means |
|---|---|
| `NMEA_ERR_NONE` | Receiving |
| `NMEA_ERR_INVALID` | A memory under `NMEA_SIZE_MIN`, or a UART with no DMA on its receive |
| `NMEA_ERR_HAL` | The HAL refused to start the reception |

A `NULL` pointer is a bug in the calling code, so it is not returned as an error: `assert_param()` stops at it, the way the HAL does. That needs **Enable Full Assert** in CubeMX (Project Manager, Code Generator), which defines `USE_FULL_ASSERT`. Turn it on while developing, and a `NULL` lands in `assert_failed()` with the file and line. Without it, nothing checks.

---

## 🧪 Running the tests

The tests run on your PC, not on hardware. The HAL is replaced by a fake UART and DMA that write each byte into the memory and give the events the HAL gives: half way, at the end, and when the line goes idle. A DMA that is not circular stops where the HAL stops it, and an error on the line stops it too. The standard's own example sentences are read, every minute of a degree to its fifth place is checked against the equation in floating point, and every way a field or a checksum can be wrong is tried. They are built as `nmea_config.h` ships, with every group on, and with each group alone. You need cmake and any C compiler, nothing else: [Unity](https://github.com/ThrowTheSwitch/Unity) is vendored into `test/unity/`, so there is nothing to install.

One command does everything:

```bash
python test/run_tests.py
```

It configures, builds and runs the suite, then tells you plainly whether it passed. Add `--clean` to start from an empty build folder.

If you prefer doing it by hand:

```bash
cmake -S test -B test/build
cmake --build test/build
ctest --test-dir test/build --output-on-failure
```

---

## ⬆️ Coming from version 2

Version 2 is kept as the release [v2.0.1](https://github.com/nimaltd/nmea/releases/tag/v2.0.1), for a project that stays on it.

Version 2 took the UART by LL with an interrupt for every byte. Version 3 takes it by the HAL with a DMA, so set the UART up again in CubeMX as [above](#-wiring-and-cubemx), and take `nmea_callback()` out of the UART's interrupt handler.

| Was | Is now |
|---|---|
| `nmea_init(&gps, USART1, 1024)`, memory from `malloc` | `nmea_init(&gps, &huart1, gps_memory, sizeof(gps_memory))` |
| `nmea_callback(&gps)` in `USART1_IRQHandler()` | `nmea_irq(&gps, Size)` in `HAL_UARTEx_RxEventCallback()` |
| `nmea_loop(&gps)`, `nmea_available()`, `nmea_available_reset()` | `nmea_read(&gps, &fix)`, and what it returns |
| `nmea_gnss_latitude_deg()`, `nmea_gnss_longitude_deg()`, a `float` | `fix.latitude`, `fix.longitude`, in 1e-7 degrees |
| `nmea_gnss_altitude_m()` | `fix.altitude`, in mm |
| `nmea_gnss_time_h()`, `_m()`, `_s()` | `fix.hour`, `fix.minute`, `fix.second`, and `fix.millisecond` |
| `nmea_gnss_date_y()`, `_m()`, `_d()` | `fix.year`, all four digits, `fix.month`, `fix.day` |
| `nmea_gnss_satellite()` | `fix.satellites` |
| `nmea_gnss_precision_m()` | `fix.hdop`, in hundredths. It was the HDOP all along, not metres |
| `nmea_gnss_speed_knots()`, `nmea_gnss_speed_kph()` | `fix.speed`, in mm/s |
| `nmea_gnss_course_deg()` | `fix.course`, in hundredths of a degree |
| `nmea_compass_true_course_deg()`, `nmea_compass_mag_course_deg()` | `fix.heading_true`, `fix.heading_magnetic` |
| `nmea_sounder_depth_m()`, `nmea_sounder_depth_offset_m()`, `nmea_sounder_temp_c()` | `fix.depth`, `fix.depth_offset`, `fix.water_temperature` |
| `_NMEA_USE_FREERTOS` in `nmea_config.h` | Nothing to set. `nmea_config.h` now has what to read |

Two faults of version 2 may have shaped your code. An empty field moved every field after it one place, so a GGA sent with no fix gave values in the wrong members. And a value once marked valid stayed valid, so a GPS that lost its fix kept reporting its last position. The [changelog](CHANGELOG.md) lists all that is fixed.

---

## 🛠️ Troubleshooting

**`NMEA_ERR_INVALID` from `nmea_init()`.** The UART has no DMA on its receive: add one in its **DMA Settings**. Or the memory is under 16 bytes.

**`nmea_read()` never returns anything, and `sentences` stays 0.** Look at three things in this order. The UART's global interrupt must be ticked in **NVIC Settings**. `HAL_UARTEx_RxEventCallback()` must call `nmea_irq()` with the right handle. And in `main()`, `MX_DMA_Init()` must come before the UART's init: some CubeMX versions put it after, and the UART then has no working DMA. Move it up in **Project Manager**, **Advanced Settings**.

**`errors` rises, and `sentences` stays 0.** The baud rate is wrong, or the line is inverted: an RS-232 device straight onto the pin. Try 4800, 9600 and 38400.

**`errors` rises slowly beside `sentences`.** `nmea_read()` comes too late for the memory. See [How big a memory](#how-big-a-memory).

**`NMEA_POSITION` comes, but never in `valid`.** The GPS has no fix yet. Outdoors with a view of the sky, a module's first fix takes from 30 seconds to a few minutes. `fix.satellites` says how many it uses.

**`has no member named 'wind_true'`, or `'NMEA_WIND_TRUE' undeclared`.** Its group is off. Set it to 1 in `nmea_config.h`: [What to read](#what-to-read) says which one it is.

**A sentence nmea does not read, or whose group is off.** It is counted in `sentences` and passed by. To have fewer bytes come, turn it off in the module's settings. XDR is not read, because what its numbers mean is each maker's own, and neither are sentences that start with `$P`, which are the makers' own as well.

---

## 🤝 Contributing

Bug reports and pull requests are welcome. See [CONTRIBUTING.md](CONTRIBUTING.md) for the style rules and how to run the tests. Nothing to sign, just open a pull request.

---

## 💖 Support

I write these libraries in my own time and give them away, because good tools should be easy to get. If this one saved you an afternoon, there are two things that genuinely help:

**⭐ Star the repo.** It costs you one click, it helps other engineers find the library, and it is the main reason I keep going.

**☕ [Buy me a coffee on Ko-fi](https://ko-fi.com/nimaltd).** Any amount is a real motivation to keep writing, documenting and maintaining this work.

[![GitHub](https://img.shields.io/badge/GitHub-Follow-black?style=for-the-badge&logo=github)](https://github.com/NimaLTD)
[![YouTube](https://img.shields.io/badge/YouTube-Subscribe-red?style=for-the-badge&logo=youtube)](https://youtube.com/@nimaltd)
[![Instagram](https://img.shields.io/badge/Instagram-Follow-purple?style=for-the-badge&logo=instagram)](https://instagram.com/github.nimaltd)
[![LinkedIn](https://img.shields.io/badge/LinkedIn-Connect-blue?style=for-the-badge&logo=linkedin)](https://linkedin.com/in/nimaltd)
[![Email](https://img.shields.io/badge/Email-Contact-red?style=for-the-badge&logo=gmail)](mailto:nima.askari@gmail.com)
[![Ko-fi](https://img.shields.io/badge/Ko--fi-Support-orange?style=for-the-badge&logo=ko-fi)](https://ko-fi.com/nimaltd)

---

## 📜 License

Apache License 2.0. See [LICENSE.md](LICENSE.md).

You are free to use this in commercial and closed source products. What the license asks in return is that you keep the copyright notice and pass along the [NOTICE](NOTICE) file, so the credit travels with the code.

The test folder vendors [Unity](https://github.com/ThrowTheSwitch/Unity) under its own MIT license, kept in [test/unity/LICENSE.txt](test/unity/LICENSE.txt). It is only used for testing and is not part of what you flash to a device.
