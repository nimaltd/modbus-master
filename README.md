# 🏭 modbus-master

[![CI](https://github.com/nimaltd/modbus-master/actions/workflows/ci.yml/badge.svg)](https://github.com/nimaltd/modbus-master/actions/workflows/ci.yml)
[![Stars](https://img.shields.io/github/stars/nimaltd/modbus-master?style=social)](https://github.com/nimaltd/modbus-master)
[![License](https://img.shields.io/badge/license-Apache--2.0-blue)](LICENSE.md)

A Modbus RTU master, over RS485 or RS232, written in C for the STM32 HAL.

It reads and writes energy meters, drives, sensors, relay boards and PLCs. The bytes move by the UART's interrupt or by DMA, and the RS485 driver is turned around for you, so the CPU is free meanwhile and a slow main loop loses nothing. It works on any STM32 family, bare metal or with an RTOS. The functions begin with `mbm_`, for Modbus master.

---

## ✨ What you get

- All eight functions for coils, inputs and registers: 1, 2, 3, 4, 5, 6, 15 and 16
- As many at once as the standard allows: 125 registers or 2000 coils in one read
- `mbm_read()` and `mbm_write()` for simple code, and `mbm_read_nb()` and `mbm_write_nb()` that return at once
- An error that says what went wrong: no answer, a wrong bit, an answer cut short, or the slave's own reason, such as `MBM_ERR_ADDRESS`
- Every answer checked in full: its CRC, its slave, its function and its length. Your values change only when all is good
- Writes to every slave at once
- The UART's interrupt for every byte, or DMA for high baud rates and busy programs
- 32 bit numbers and floats in all four byte orders
- The RS485 driver on any GPIO pin, on the UART's own DE pin, or one that turns by itself
- The silence the standard wants between two frames, at every baud rate
- As many buses as you like, each with a handle of its own
- Small: about 2 KB of flash, and 300 bytes of RAM for each bus
- Unit tested on every commit

Modbus ASCII and Modbus TCP are not in it. For a slave there is [modbus-slave](https://github.com/nimaltd/modbus-slave).

---

## 📁 Layout

```
src/    mbm.h, mbm.c, mbm_config.h, mbm_version.h
test/   host unit tests, run on a PC
```

Installed into a project, the code keeps its `src/` folder, with the README, changelog and licence files around it. There is no `test/`: the section below about the tests refers to this repository, not to an installed copy.

`mbm_version.h` is for code that needs to know the version: `#if MBM_VERSION >= MBM_VERSION_OF(2, 0, 0)`, or `MBM_VERSION_STRING` to print it.

---

## ⚙️ Installing it

[libNIMA](https://github.com/nimaltd/libNIMA) copies the library into your project, `mbm_config.h` included, and adds it to your CMake, STM32CubeIDE, Keil, IAR or Makefile project for you. Your project file is backed up first.

Get it once per machine from [its releases page](https://github.com/nimaltd/libNIMA/releases/latest): the installer for Windows, macOS or Linux, which puts the `libnima` command on your PATH as well.

Then, from the root of your STM32 project:

```bash
libnima nimaltd/modbus-master
```

mbm waits and locks through [osal](https://github.com/nimaltd/osal), so with an RTOS the wait sleeps and other threads run. libNIMA puts osal in first, and asks for its folder like any library. If another library already brought osal into your project, that copy is kept and nothing is asked.

### From a downloaded zip

Downloaded this repository with **Code**, **Download ZIP**? Give libNIMA the zip in place of `nimaltd/modbus-master`, with no need to unpack it:

```bash
libnima D:/Downloads/modbus-master-main.zip
```

Only the files the library needs are copied into your project, and the zip is left alone. An unpacked folder works the same way. On a machine with no internet, give it the osal zip as well, `libnima D:/Downloads/modbus-master-main.zip D:/Downloads/osal-main.zip`, so it does not try to fetch osal. [libNIMA's README](https://github.com/nimaltd/libNIMA#using-it) has every option, and how to install on a machine with no internet at all.

### Updating, and pinning a version

Run the same command again. Every file is replaced, and your settings in `mbm_config.h` are kept: whatever is between `USER CODE BEGIN MBM_CONFIGURATION` and `USER CODE END MBM_CONFIGURATION`. Anything you changed outside those lines is saved to a `.bak` file first. osal is updated only when mbm needs a newer one, and your `osal_config.h` is kept the same way.

By default you get the newest code on `main`. To hold a project on one version, add `--ref` with a commit:

```bash
libnima nimaltd/modbus-master --ref 95f27ae
```

### Or copy the files in by hand

1. Copy `src/mbm.h`, `src/mbm_config.h` and `src/mbm_version.h` into your project's `Core/Inc`
2. Copy `src/mbm.c` into your project's `Core/Src`
3. Copy every header in the `src` folder of [osal](https://github.com/nimaltd/osal) into `Core/Inc`

### Or add the whole repository to a CMake build

If you keep this repository as a submodule rather than installing it:

```cmake
add_subdirectory(osal)     # mbm needs it, and links it for you
add_subdirectory(modbus-master)
target_link_libraries(${CMAKE_PROJECT_NAME} nimaltd::mbm)
```

`target_link_libraries` has no `PRIVATE` on purpose. CubeMX links your application without one, and CMake refuses to mix the two forms on one target.

The target is INTERFACE, the same kind `libnima` writes: the sources compile as part of your own target, so they find `main.h` and the HAL with your include paths and defines.

---

## 🔌 Wiring and CubeMX

### The RS485 driver

A MAX3485, SP3485 or any other for 3.3 V:

| Driver | Goes to |
|---|---|
| DI | TX of the UART |
| RO | RX of the UART |
| DE and /RE, joined | Any GPIO pin |
| A and B | The bus. When nothing answers, try them the other way round: makers do not agree on which is which |

Give the bus a ground wire too, and 120 ohm between A and B at its two ends, and only there. With no resistors that hold A above B while nobody sends, 560 ohm to 3.3 V and to ground or what the driver's datasheet says, the receiver may see bytes that nobody sent.

A module with no DE pin turns by itself, and RS232 needs none. Both work the same.

### In CubeMX

- **The UART**: Mode **Asynchronous**. Baud rate, parity and stop bits as the slaves have them
- **Word Length** counts the parity: **8 Bits** with parity **None**, and **9 Bits (including Parity)** with **Even** or **Odd**. `mbm_init()` refuses anything else
- **NVIC Settings**: enable the UART's **global interrupt**
- **DMA Settings**: nothing, unless you choose [DMA](#by-interrupt-or-by-dma)
- **RX** pin: **Pull-up**. RO of the driver floats while the master sends
- **DE** pin: **GPIO_Output**, **Push Pull**, output level **Low**, User Label `RS485_DE`

Many STM32 have a DE pin in the UART itself, as **Hardware Flow Control (RS485)**. With that on, give `mbm_init()` `NULL` and 0 in place of a pin.

The UART belongs to the library. Nothing else may send or receive on it, `printf()` included.

---

## 🚀 Getting started

```c
#include "mbm.h"

mbm_t bus;

int main(void)
{
    uint16_t values[2];
    uint16_t speed = 1500;

    /* ... HAL init, MX_GPIO_Init(), MX_USART1_UART_Init() ... */

    mbm_init(&bus, &huart1, RS485_DE_GPIO_Port, RS485_DE_Pin);

    while (1)
    {
        /* Slave 17, two holding registers from address 100 on. */
        if (mbm_read(&bus, 17, MBM_READ_HOLDING_REGS, 100, values, 2) == MBM_ERR_NONE)
        {
            /* values[0] is register 100, and values[1] is 101. */
        }

        /* Slave 17, register 200. */
        mbm_write(&bus, 17, MBM_WRITE_REG, 200, &speed, 1);

        HAL_Delay(500);
    }
}
```

And in a user code section of the same file, the callback that turns from sending to receiving:

```c
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1)
    {
        mbm_irq(&bus);
    }
}
```

**Every request fails with `MBM_ERR_UART` without it.** It is short: it turns the driver around and starts the receiver.

### What to read and write

| Function | What | At most |
|---|---|---|
| `MBM_READ_COILS` | Bits you can also write | 2000 |
| `MBM_READ_INPUTS` | Bits you can only read | 2000 |
| `MBM_READ_HOLDING_REGS` | Registers you can also write | 125 |
| `MBM_READ_INPUT_REGS` | Registers you can only read | 125 |
| `MBM_WRITE_COIL` | One coil | 1 |
| `MBM_WRITE_REG` | One holding register | 1 |
| `MBM_WRITE_COILS` | Coils, one after the other | 1968 |
| `MBM_WRITE_REGS` | Holding registers, one after the other | 123 |

All of them take and give one `uint16_t` for each. A coil or an input reads as 0 or 1. To write one, 0 is off and anything else is on.

**Addresses count from 0.** Many manuals count from 1 and put the kind in front: their 40001 is holding register 0, 40101 is holding register 100, and 30001 is input register 0. When a value is always the neighbour's, this is why.

Some slaves know only `MBM_WRITE_REG`, and some only `MBM_WRITE_REGS`. The other one gives `MBM_ERR_FUNCTION`.

### 32 bits and floats

They take two registers, and makers do not agree on the order. Take the one that gives a sensible number:

```c
uint16_t regs[2];

if (mbm_read(&bus, 17, MBM_READ_INPUT_REGS, 0, regs, 2) == MBM_ERR_NONE)
{
    float    volts = mbm_to_float(regs, MBM_ORDER_ABCD);
    uint32_t count = mbm_to_u32(regs, MBM_ORDER_CDAB);
}
```

| Order | The registers for 12.56, which is 0x4148F5C3 |
|---|---|
| `MBM_ORDER_ABCD` | `0x4148`, `0xF5C3`: what the standard does |
| `MBM_ORDER_CDAB` | `0xF5C3`, `0x4148` |
| `MBM_ORDER_BADC` | `0x4841`, `0xC3F5` |
| `MBM_ORDER_DCBA` | `0xC3F5`, `0x4841` |

`mbm_from_float()` and `mbm_from_u32()` do it the other way round, for `mbm_write()`. A signed number is a cast: `(int16_t)values[0]`, or `(int32_t)mbm_to_u32(...)`.

### Without waiting

`mbm_read()` waits for the answer, 40 to 100 ms at 9600 baud. When your loop has other things to do, start it as a job and ask on every turn:

```c
mbm_err_t err = mbm_process(&bus);

if (err != MBM_ERR_BUSY)
{
    if (err == MBM_ERR_NONE)
    {
        /* values has what the last job read. */
    }

    /* The next one. */
    mbm_read_nb(&bus, 17, MBM_READ_HOLDING_REGS, 100, values, 2);
}
```

- `mbm_read_nb()` and `mbm_write_nb()` return `MBM_ERR_NONE` once the job has begun, or at once what is wrong. `MBM_ERR_BUSY` means that another job runs, and nothing happened
- `mbm_process()` moves the job on. It returns `MBM_ERR_BUSY` while it runs, then how it ended. Asked again, it says the same until the next job
- `values` has to stay where it is until a read has ended. After `mbm_write_nb()` it is free at once
- The bytes come in by themselves, so a loop that is late by a second loses nothing. The next request only goes out later

### Several slaves in turn

```c
static const uint8_t slaves[] = { 1, 2, 5 };
static uint16_t      power[3];
static uint8_t       n = 0;

if (mbm_process(&bus) != MBM_ERR_BUSY)
{
    n = (n + 1) % 3;
    mbm_read_nb(&bus, slaves[n], MBM_READ_INPUT_REGS, 12, &power[n], 1);
}
```

A slave that is off costs `MBM_TIMEOUT_MS` each time. With many of them, ask the ones that did not answer less often.

### Every slave at once

`MBM_BROADCAST` as the slave writes to all of them. None answers, so `MBM_ERR_NONE` only says that it went out. The bus is left alone for `MBM_BROADCAST_MS` after it.

### Settings

They are in `mbm_config.h`:

| Setting | As it ships | What it is |
|---|---|---|
| `MBM_TRANSFER` | `MBM_TRANSFER_INTERRUPT` | What moves the bytes: the UART's interrupt, or `MBM_TRANSFER_DMA` |
| `MBM_TIMEOUT_MS` | 500 | How long a slave may take to begin its answer. The time for its bytes comes on top by itself |
| `MBM_BROADCAST_MS` | 200 | How long the bus is left alone after a write to every slave |

### By interrupt or by DMA

As it ships, the UART's interrupt moves the bytes, one at a time. At 9600 baud that is one interrupt in a millisecond, which no CPU notices, and it needs nothing more in CubeMX.

At 115200 baud a byte comes every 87 microseconds. When something keeps the interrupt waiting for longer than that, such as another one of a higher priority, a byte is lost and the request ends with `MBM_ERR_UART`. By DMA that cannot happen, and the CPU has nothing to do for the bytes. So take it above 38400 baud when your program has much to do:

1. In CubeMX, the UART, **DMA Settings**, **Add**: one for its **TX** and one for its **RX**. Leave both at **Mode Normal**, data width **Byte**, and **Use Fifo** off where there is one. A family with a GPDMA, such as the H5 and U5, has them on the GPDMA's own page instead: two channels in **Standard Request Mode**, with the UART's TX and RX as their requests, and the address increment enabled on the memory's side
2. In `mbm_config.h`: `#define MBM_TRANSFER  MBM_TRANSFER_DMA`

The UART's global interrupt stays on, and `HAL_UART_TxCpltCallback()` still calls `mbm_irq()`. Nothing else changes in your code. On an STM32H743 it took 3.7 KB more flash, nearly all of it the HAL's DMA functions, which are there already when something else in the project uses DMA. With several buses, all of them go by DMA.

On an F7 or H7 with the data cache on, the DMA and the CPU can see different copies of the memory. The bytes are in the `mbm_t`, so keep it where the cache does not reach, or turn the cache off. On an H7, DMA1 and DMA2 cannot reach the DTCM RAM at `0x20000000`, so keep it in AXI SRAM at `0x24000000` or higher.

### With an RTOS

Set `OSAL_RTOS` in your `osal_config.h`:

| Value | For |
|---|---|
| `OSAL_RTOS_NONE` | Bare metal, no RTOS |
| `OSAL_RTOS_CMSIS_V1` | FreeRTOS through CMSIS-RTOS v1, `cmsis_os.h` |
| `OSAL_RTOS_CMSIS_V2` | FreeRTOS through CMSIS-RTOS v2, `cmsis_os2.h` |
| `OSAL_RTOS_THREADX` | ThreadX, `tx_api.h` |

`mbm_read()` and `mbm_write()` then sleep while they wait, and other threads run. Any number of threads may call them, and they take turns. A job from `mbm_read_nb()` belongs to the thread that started it, which also calls `mbm_process()`. While it runs, the others get `MBM_ERR_BUSY`.

They look for the answer at every tick of the RTOS. To have them return the moment it is in, call `mbm_irq()` when the receiver is done as well:

```c
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1)
    {
        mbm_irq(&bus);
    }
}
```

That saves up to a tick for each request, and the next one may go out that much sooner. Bare metal, and for the `_nb` calls, it is not needed.

`mbm_irq()` calls the RTOS from this second callback only. With it, FreeRTOS wants the interrupts of the UART and its DMA at priority 5 or a greater number, as CubeMX sets them. Without it, they may have any priority.

Start the RTOS first. With one set, call every other function from a thread, `mbm_init()` included, and never from `main()` before the kernel starts.

### Several buses

Each has an `mbm_t` and a UART of its own, and an `if` of its own in `HAL_UART_TxCpltCallback()`.

---

## 🧰 API

| Function | What it does |
|---|---|
| `mbm_err_t mbm_init(mbm_t *handle, UART_HandleTypeDef *huart, GPIO_TypeDef *de_port, uint16_t de_pin)` | Set up a bus. `NULL` and 0 for no DE pin |
| `void mbm_irq(mbm_t *handle)` | From `HAL_UART_TxCpltCallback()`, and with an RTOS from [`HAL_UART_RxCpltCallback()`](#with-an-rtos) if you like |
| `mbm_err_t mbm_read(mbm_t *handle, uint8_t slave, mbm_function_t function, uint16_t address, uint16_t *values, uint16_t count)` | Read, and wait for it |
| `mbm_err_t mbm_write(mbm_t *handle, uint8_t slave, mbm_function_t function, uint16_t address, const uint16_t *values, uint16_t count)` | Write, and wait for it |
| `mbm_err_t mbm_read_nb(...)`, `mbm_err_t mbm_write_nb(...)` | The same as a job. Return at once |
| `mbm_err_t mbm_process(mbm_t *handle)` | Move the job on, and say how it goes |
| `uint32_t mbm_to_u32(const uint16_t regs[2], mbm_order_t order)`, `float mbm_to_float(...)` | One number of two registers |
| `void mbm_from_u32(uint16_t regs[2], uint32_t value, mbm_order_t order)`, `void mbm_from_float(...)` | Two registers of one number |

| Error | Means |
|---|---|
| `MBM_ERR_NONE` | Done, or started. It is 0 |
| `MBM_ERR_INVALID` | A handle that is not set up, a UART without 8 bits of data or without the DMA that was chosen, or a function, address or count out of range |
| `MBM_ERR_BUSY` | A job runs |
| `MBM_ERR_UART` | The request did not go out, as `mbm_irq()` was not called or something else uses the UART. Or a byte of the answer was lost, as an interrupt of a higher priority took too long: [DMA](#by-interrupt-or-by-dma) helps there |
| `MBM_ERR_TIMEOUT` | No answer |
| `MBM_ERR_ANSWER` | An answer that was cut short, or not the one to this request |
| `MBM_ERR_CRC` | An answer with a bit wrong |
| `MBM_ERR_MUTEX` | The RTOS could not create the mutex, usually a heap that is too small, or refused it, as from an interrupt |
| `MBM_ERR_FUNCTION`, 101 | The slave does not know this function |
| `MBM_ERR_ADDRESS`, 102 | The slave has no such address, or not as many from there on |
| `MBM_ERR_VALUE`, 103 | The slave does not take this count or this value |
| `MBM_ERR_DEVICE`, 104 | The slave failed while it did it |
| `MBM_ERR_ACCEPTED`, 105 | The slave needs long for it, and has begun |
| `MBM_ERR_OCCUPIED`, 106 | The slave is at something long. Try again later |
| 107 and more | Any other code from the slave, plus 100 |

Only `mbm_irq()` may be called from an interrupt.

A `NULL` pointer is a bug in the calling code, so it is not returned as an error: `assert_param()` stops at it, the way the HAL does. That needs **Enable Full Assert** in CubeMX (Project Manager, Code Generator), which defines `USE_FULL_ASSERT`. Turn it on while developing, and a `NULL` lands in `assert_failed()` with the file and line. Without it, nothing checks.

---

## 🧪 Running the tests

The tests run on your PC, not on hardware. They have a UART and a slave of their own, with all its coils and registers, and a clock that moves by the microsecond. The slave answers late, cuts its answer short, gets bits wrong, or answers for another one, and the interrupt comes at every point there is. All of it runs by interrupt and by DMA. After each fault the next request has to work, and it may not run into what the slave still sends. You need cmake and any C compiler, nothing else: [Unity](https://github.com/ThrowTheSwitch/Unity) is vendored into `test/unity/`, so there is nothing to install.

One command does everything:

```bash
python test/run_tests.py
```

It configures, builds and runs the suite, then tells you plainly whether it passed. The RTOS is osal's, which has its own tests. Add `--clean` to start from an empty build folder.

If you prefer doing it by hand:

```bash
cmake -S test -B test/build
cmake --build test/build
ctest --test-dir test/build --output-on-failure
```

---

## ⬆️ Coming from version 1

Version 1 is kept as the release [v1.3.2](https://github.com/nimaltd/modbus-master/releases/tag/v1.3.2), for a project that stays on it.

| Was | Is now |
|---|---|
| `mmodbus.h`, `mmodbus.c`, `mmodbusConfig.h` at the top | `src/mbm.h`, `src/mbm.c`, `src/mbm_config.h` |
| The LL drivers for the USART, and registers only the STM32F4 kind has | The HAL, on every family. Set the USART back to HAL in CubeMX |
| `mmodbus_init(timeout)` | `mbm_init(&bus, &huart1, port, pin)`, and `MBM_TIMEOUT_MS` in `mbm_config.h` |
| `_MMODBUS_USART`, `_MMODBUS_CTRL_GPIO` and `_PIN` | Given to `mbm_init()` |
| `mmodbus_callback()` in the USART's interrupt handler | Gone from there. `mbm_irq(&bus)` in `HAL_UART_TxCpltCallback()` |
| `mmodbus_callback_txDMA()`, `_MMODBUS_TXDMA` | `MBM_TRANSFER_DMA` in `mbm_config.h`, for both directions, and no callback |
| `_MMODBUS_FREERTOS` | `OSAL_RTOS` in `osal_config.h` |
| `mmodbus_readCoils(s, a, n, bytes)`, `mmodbus_readDiscreteInputs()` | `mbm_read(&bus, s, MBM_READ_COILS, a, values, n)`, `MBM_READ_INPUTS`. One value for each, not eight in a byte |
| `mmodbus_readHoldingRegisters16i()`, `mmodbus_readInputRegisters16i()` | `mbm_read()` with `MBM_READ_HOLDING_REGS`, `MBM_READ_INPUT_REGS` |
| The `32i` and `32f` reads, `mmodbus_set32bitOrder()` | Read two registers for each, then `mbm_to_u32()` or `mbm_to_float()` with the order |
| `mmodbus_set16bitOrder()` | `__REV16(value)`, for the few slaves that swap the two bytes |
| `mmodbus_writeCoil()`, `mmodbus_writeHoldingRegister16i()` | `mbm_write()` with `MBM_WRITE_COIL`, `MBM_WRITE_REG` |
| `mmodbus_writeHoldingRegisters16i()` | `mbm_write()` with `MBM_WRITE_REGS` |
| `true` when it worked | `MBM_ERR_NONE`, which is 0. So check for it by name |

The [changelog](CHANGELOG.md) lists what is fixed.

---

## 🛠️ Troubleshooting

**`MBM_ERR_INVALID` from `mbm_init()`.** The word length does not count the parity: **9 Bits (including Parity)** with Even or Odd, and 8 with None. Or `mbm_init()` comes before `MX_USART1_UART_Init()`. With `MBM_TRANSFER_DMA`, also when the UART has no DMA for its TX and its RX, or one that is Circular.

**Always `MBM_ERR_UART`.** `HAL_UART_TxCpltCallback()` does not call `mbm_irq()`, or the UART's global interrupt is off in CubeMX. With DMA there are two more: `MX_DMA_Init()` has to come before the UART's init in `main()`, which you set in **Project Manager**, **Advanced Settings**, and on an H7 the `mbm_t` must not be in DTCM RAM.

**Always `MBM_ERR_TIMEOUT`.** The slave hears nothing it knows. In this order: A and B the other way round, its address, baud rate and parity, a ground wire, and DE, which has to be high while the master sends.

**`MBM_ERR_ANSWER` or `MBM_ERR_CRC` with some slaves, or now and then.** Bytes on the bus that nobody sent. Set the RX pin to Pull-up, put the 120 ohm resistors at the two ends only, and hold A above B with resistors as above. With all requests, look at the baud rate.

**`MBM_ERR_ADDRESS` for an address that is in the manual.** The manual counts from 1: take 1 off. Or it is an input register and not a holding register.

**A value that makes no sense.** For one register, the neighbour's address. For two, the byte order.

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
