# Changelog

The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project follows [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [2.0.0] - 2026-12-26

Written anew, with `mbm_` for every name. The [README](README.md) lists every old
call with its new one, under "Coming from version 1".

### Changed

- **The STM32 HAL in place of the LL drivers, on every family.** Version 1 built only
  for those with the USART of the STM32F4.
- **A handle for each bus**, set up by `mbm_init()`. Version 1 had one, set in
  `mmodbusConfig.h`.
- **`mbm_read()` and `mbm_write()` do it all**, with the function as an argument, and
  return an error that says what went wrong, the slave's own reason included.
- The bytes move by the UART's interrupt, or by DMA in both directions with
  `MBM_TRANSFER_DMA`. Version 1 had DMA only to send. The RS485 driver is turned
  around by an interrupt either way.
- Coils and inputs come as one value each, not as eight in a byte.
- Waits and the mutex go through [osal](https://github.com/nimaltd/osal) 1.3.0 or
  newer, for bare metal, FreeRTOS and ThreadX. With an RTOS, `mbm_irq()` in
  `HAL_UART_RxCpltCallback()` ends a call when the answer is in, and not at the next
  tick.
- The repository is called modbus-master. It was master-modbus, and the old address
  leads to it.
- Everything in an `mbm_t` is the library's own, and is in its member `priv` now.
- The licence is Apache 2.0.

### Added

- `mbm_read_nb()`, `mbm_write_nb()` and `mbm_process()`, which never wait.
- Writes of several coils, and writes to every slave.
- Unit tests, with CI on every commit.
- `libnima.yml`, so [libNIMA](https://github.com/nimaltd/libNIMA) can install it.

### Fixed

- **More than 29 registers in one read did not fit its buffer.** Now 125 do.
- **The length in an answer was believed as it came**, and the CRC looked for there
  and the bytes copied to the caller by it, also when it was not what was asked for.
- A request right after an answer left no silence between the two, and slaves took
  them for one frame.
- An answer to an earlier request could pass for the one to this.
- The first 2.0.0 did not compile for the STM32F030 and F070.

## [1.3.2] - 2022-09-10

Quicker reception, and writes of several registers.

## [1.0.0] - 2020-04-15

The first version.
