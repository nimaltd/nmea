# Contributing

Thanks for wanting to help. Bug reports, fixes and new features are all welcome.
There is no contributor agreement to sign: under section 5 of the Apache Licence
2.0, anything you submit for inclusion is covered by the project's own licence.

## Reporting a bug

Open an issue and include the STM32 you are using, the UART's and its DMA's
settings in CubeMX, the device that sends and its baud rate, what `nmea_read()`
returned with `sentences` and `errors`, and the smallest piece of code that shows
the problem. A few lines of what the device really sends, caught with a USB to
serial adapter, say more than anything else: a sentence that reads wrong can then
go straight into a test.

## Making a change

1. Add or update a test in `test/test_nmea.c` that fails before your change
   and passes after it. The tests have a UART and a DMA of their own, which give
   the events the HAL gives, circular and not, so they see a sentence that comes
   in pieces, one that runs past the end of memory, and a reception stopped by an
   error. If a change cannot be covered by a test, say why in the pull request.
2. Run the tests:

   ```bash
   python test/run_tests.py
   ```

   There is one build, since nmea has no settings.

3. Match the existing code style. The short version: 4 spaces and no tabs, Allman
   braces, `snake_case`, every file scope name prefixed with `nmea_`, a Doxygen
   block on every public function, section banners at 103 columns, and comments
   in plain 7-bit ASCII with no em dashes. A `.clang-format` in the project root
   handles the mechanical parts:

   ```bash
   clang-format -i src/nmea.c src/nmea.h
   ```

4. Keep the layers apart. `src/nmea.h` includes only the standard headers and
   `main.h`, for the HAL's UART, and `src/nmea.c` adds `string.h`. That is what
   lets the tests replace the HAL on a PC. And keep the interrupt short:
   `nmea_irq()` only notes how far the DMA has written, and every sentence is
   read in `nmea_read()`.

## What CI checks

Every pull request runs two jobs, and both must be green:

- the full test suite on Ubuntu, with `-Wall -Wextra -Wpedantic -Werror -Wundef`
- a cross compile of `src/nmea.c` for Cortex-M0, M0+, M4, M7 and M33, with the
  same warning settings

Warnings are errors, so a build that warns will not merge.

## Questions

Open an issue, or reach me at nima.askari@gmail.com.
