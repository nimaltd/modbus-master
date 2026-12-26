# Contributing

Thanks for wanting to help. Bug reports, fixes and new features are all welcome.
There is no contributor agreement to sign: under section 5 of the Apache Licence
2.0, anything you submit for inclusion is covered by the project's own licence.

## Reporting a bug

Open an issue and include the STM32 you are using, the slave and the page of its
manual with the registers, the RS485 driver and how it is wired, how CubeMX has the
UART, your `mbm_config.h`, the RTOS set in your `osal_config.h`, the error value you
got back, and the smallest piece of code that shows the problem. The bytes on the bus
from a logic analyser or a USB adapter help more than anything. A failing test is
even better, see below.

## Making a change

1. Add or update a test in `test/test_mbm.c` that fails before your change and
   passes after it. The file has a UART, a slave and a clock of its own, so most of
   what can go wrong on a bus can be tested without hardware. If a change cannot be
   covered by a test, say why in the pull request.
2. Run the tests:

   ```bash
   python test/run_tests.py
   ```

   There are two builds: `mbm_config.h` as it ships on a UART with a FIFO, and other
   times on one without. There is none per RTOS: mbm reaches the RTOS only through
   osal, and osal's own tests cover each one.

3. Match the existing code style. The short version: 4 spaces and no tabs, Allman
   braces, `snake_case`, every file scope name prefixed with `mbm_`, a Doxygen
   block on every public function, section banners at 103 columns, and comments
   in plain 7-bit ASCII with no em dashes. A `.clang-format` in the project root
   handles the mechanical parts:

   ```bash
   clang-format -i src/mbm.c src/mbm.h
   ```

4. Keep the interrupt short. `mbm_irq()` turns the driver around and starts the
   receiver. What came in is looked at in `mbm_process()`. And nothing RTOS specific
   belongs in mbm: it goes in osal.

A change to a time should also be tried with a real slave, and the pull request should
say with which.

## What CI checks

Every pull request runs two jobs, and both must be green:

- the full test suite on Ubuntu, with `-Wall -Wextra -Wpedantic -Werror -Wundef`
- a cross compile of `src/mbm.c` for Cortex-M0+, M4, M7 and M33 with the same
  warning settings, against the real osal, for each RTOS, by interrupt and by DMA

Warnings are errors, so a build that warns will not merge.

## Questions

Open an issue, or reach me at nima.askari@gmail.com.
