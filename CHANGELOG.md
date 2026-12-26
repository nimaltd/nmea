# Changelog

The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project follows [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [3.0.0] - 2026-12-17

Written anew. The [README](README.md) lists every old call with its new one,
under "Coming from version 2".

### Changed

- **The UART is the HAL's, with a DMA and the idle line event**, in place of LL
  with an interrupt for every byte. The interrupt, `nmea_irq()` from
  `HAL_UARTEx_RxEventCallback()`, only notes how far the DMA has written. The
  sentences are read in `nmea_read()`, in your loop or thread. A circular DMA
  and a normal one both work.
- **One call reads.** `nmea_read()` reads what came, copies the values into an
  `nmea_data_t`, and returns the bits of the values that came. It replaces
  `nmea_loop()`, `nmea_available()`, `nmea_available_reset()` and the 20 getters.
- **No floating point.** The position is in 1e-7 degrees, about a centimetre,
  where a `float` held a longitude near 180 degrees to 1.7 m. The altitude and
  the depth are in mm, the speed in mm/s, the angles and temperatures in
  hundredths.
- **The memory is yours**, given to `nmea_init()`, in place of `malloc`.
- The time has its milliseconds, and the year all four digits.
- **`nmea_config.h` says what to read.** Eight settings, one for each group of
  sentences. A group that is off takes no flash and no RAM. The FreeRTOS setting
  is gone, since nothing needs it.
- **What the handle holds is in groups**: the values and the two counts in `data`, the
  satellites in `sky`, so `gps.sky.in_view`, and what the library keeps for itself in
  `priv`.
- The licence is Apache 2.0.

### Fixed

- **An empty field moved every field after it one place.** The fields were cut
  with `strtok()`, which passes over empty ones, so a GGA sent before a fix gave
  values in the wrong members.
- **A value once valid stayed valid.** A GPS that lost its fix kept reporting
  its last position. Now a GGA with no fix, or an RMC that is void, takes the
  position away, and the same for every value that comes empty.
- **Bytes were thrown away** while a sentence waited for `nmea_available_reset()`.
- Only the first sentence of each kind in the buffer was read, and the rest
  dropped.
- `nmea_gnss_precision_m()` returned the HDOP, which is not in metres. It is
  `hdop` now, in hundredths.

### Added

- `sentences` and `errors`, which count the sentences read, and those dropped
  for a bad checksum, a cut, or a value that does not read.
- Talkers other than GP: GN, GL, GA, HE, HC, SD, YX and any other.
- GNS, GLL, VTG and ZDA for the position, the time, the date and the speed.
- GSA and GST: the kind of fix, its PDOP and VDOP, and how far off it may be.
- GSV: every satellite in view, of every system and band.
- THS, HDG, ROT and RSA: the variation, the rate of turn and the rudder.
- DBT, VHW and VLW: the speed through the water and the distance.
- MWV and MWD, the wind. MDA, the air. RMB, the way to a waypoint.
- Host unit tests, run on every commit.
