# pl-serial

Portable serial port library in C for microcontrollers and PCs.

- One API for all platforms, implemented by a platform-independent core and a
  backend per platform
- Non-blocking data transfer through lock-free ring buffers
- 5 to 9 data bits, all parity modes, flow control per direction, modem lines,
  RS-485, break and error counters, where supported by the platform
- No dynamic memory allocation
- C11, headers compatible with C++20

| Backend | Status |
|---|---|
| Linux (termios) | Available |
| STM32F4 (STM32Cube HAL, DMA) | Available |
| ATmega128A (interrupts) | Available |
| Windows (Win32) | Planned |

The API is declared in `core/pl_serial.h`. Structure, semantics and the
limitations of each backend are described in [docs/design.md](docs/design.md).

## Usage

Add the repository as a submodule and link the core and a backend:

```cmake
add_subdirectory(external/pl-serial)
target_link_libraries(app PRIVATE pl::serial pl::serial_posix)
```

```c
#include "pl_serial.h"
#include "pl_serial_posix.h"

static uint8_t rx[1024], tx[1024];
static pl_serial_posix_t ctx;
static pl_serial_port_t port;

bool open_port(const char *path)
{
    const pl_serial_buffers_t buffers = {
        .rx = rx, .rx_size = sizeof rx, .tx = tx, .tx_size = sizeof tx};
    const pl_serial_config_t config = {.baud = 115200, .data_bits = 8};

    if (pl_serial_posix_open(&ctx, path) != PL_SERIAL_OK) {
        return false;
    }
    pl_serial_init(&port, &pl_serial_posix, &ctx, &buffers);
    return pl_serial_configure(&port, &config) == PL_SERIAL_OK &&
           pl_serial_start(&port) == PL_SERIAL_OK;
}
```

On an STM32F4, the backend uses the handle and the HAL of a project generated
by STM32CubeMX. The required settings are listed in
`backends/stm32/pl_serial_stm32.h`. "Call HAL handler" is disabled for the
interrupt of the UART, whose handler calls the backend instead:

```cmake
set(PL_SERIAL_STM32_HAL_TARGET stm32cubemx)
set(PL_SERIAL_STM32_HAL_HEADER stm32f4xx_hal.h)
add_subdirectory(external/pl-serial)
target_link_libraries(app PRIVATE pl::serial pl::serial_stm32)
```

```c
static uint8_t dma[256];
static pl_serial_stm32_t ctx;

const pl_serial_stm32_hw_t hw = {
    .huart = &huart3, .rx_buffer = dma, .rx_buffer_size = sizeof dma};

if (pl_serial_stm32_init(&ctx, &hw) == PL_SERIAL_OK) {
    pl_serial_init(&port, &pl_serial_stm32, &ctx, &buffers);
}
```

```c
void USART3_IRQHandler(void)
{
    pl_serial_stm32_irq_handler(&ctx);
}
```

On an ATmega128A, the backend accesses a USART directly. The application defines
its interrupt vectors with a macro. Requirements and supported baud rates are
listed in `backends/avr/pl_serial_avr.h`:

```cmake
set(PL_SERIAL_AVR ON)
add_subdirectory(external/pl-serial)
target_link_libraries(app PRIVATE pl::serial pl::serial_avr)
```

```c
static pl_serial_avr_t ctx;

PL_SERIAL_AVR_USART_ISR(1, &ctx)

const pl_serial_avr_hw_t hw = {.usart = 1, .clock_hz = 8000000};

pl_serial_avr_init(&ctx, &hw);
pl_serial_init(&port, &pl_serial_avr, &ctx, &buffers);
```

avr-gcc implements 16-bit atomic access by calls to `__atomic_load_2()` and
`__atomic_store_2()`, which avr-libc does not provide. An implementation is
included in `external/embedded-tools/targets/avr/atomic.c`.

## Building and testing

Requirements: CMake 3.25, Ninja and the toolchain of the selected preset.
Dependencies are included as submodules; clone with `--recurse-submodules`.

| Preset | Toolchain | Action |
|---|---|---|
| `host` | GCC, AddressSanitizer, UBSan | Build and test |
| `host-clang` | Clang, AddressSanitizer, UBSan | Build and test |
| `host-tsan` | GCC, ThreadSanitizer | Build and test |
| `tidy` | clang-tidy | Static analysis |
| `cortex-m4` | arm-none-eabi-gcc, STM32F4 | Build |
| `stm32f407` | arm-none-eabi-gcc, probe-rs | Test on an STM32F407 board |
| `avr` | avr-gcc, ATmega128A | Build |
| `avr-sim` | avr-gcc, simavr (ATmega1284P) | Test in simulation |

```sh
cmake --workflow --preset host
```

### Hardware tests: STM32

The STM32 backend is tested on an EVK407I board (STM32F407) connected to a
serial adapter: PC10 (TX), PC11 (RX) and GND, 3.3 V levels. The test bench
transmits data in both directions, provokes errors and runs self-tests on the
target. It exits with status 0 if all tests have passed.

```sh
cd tests/targets/evk407i
cmake --preset Release
cmake --build --preset Release
probe-rs download --chip STM32F407IGTx build/Release/evk407i.elf
probe-rs reset --chip STM32F407IGTx
cd ../../..
build/host/tests/bench/pl_serial_bench /dev/ttyUSB0        # approx. 1 min
build/host/tests/bench/pl_serial_bench /dev/ttyUSB0 600    # plus 10 min echo
```

The adapter must support 921600 baud and mark and space parity, for example a
CP2102. The project in `tests/targets/evk407i` is generated with STM32CubeMX
6.18.1 from `evk407i.ioc`; the test firmware is in `App/`.

### Hardware tests: ATmega128A

The AVR backend is tested on an ATmega128A with an 8 MHz crystal. USART1 is
connected to an Arduino Uno, which generates frames, errors and line levels
independently of this library. Both boards use 5 V levels:

| ATmega128A | Uno | Function |
|---|---|---|
| PD3 (TXD1) | D0 | Data |
| PD2 (RXD1) | D1 | Data |
| PC0 | D2 | RTS |
| PE4 (INT4) | D3 | CTS |
| PC3 | D4 | DTR, RS-485 driver enable |
| PE5 (INT5) | D5 | DSR |
| PE6 (INT6) | D6 | DCD |
| PE7 (INT7) | D7 | RI |
| PE1 (TXD0) | - | Results, to the RX pin of a serial adapter |
| GND | GND | Common ground, also of the adapter |

The Uno is programmed through its boot loader. PD3 drives the same pin of the
Uno as its USB interface, so the ATmega128A must be held in reset or erased
meanwhile. The fuses of the ATmega128A select the crystal, enable the brown-out
detector at 2.7 V and disable the ATmega103 compatibility mode (low 0xBF,
extended 0xFF).

```sh
cd tests/targets/uno
cmake --preset Release && cmake --build --preset Release
avrdude -c arduino -p m328p -P /dev/ttyACM0 -b 115200 -D \
    -U flash:w:build/Release/peer.hex:i
cd ../atmega128a
cmake --preset Release && cmake --build --preset Release
stty -F /dev/ttyUSB0 38400 raw -echo && cat /dev/ttyUSB0 &   # results
avrdude -c usbasp -p m128a -B 187.5kHz \
    -U flash:w:build/Release/bench_target.hex:i
```

The tests start after programming and after every reset, and take approx. 1 min.
The last line of the output is the number of failed tests.

### Checks

Formatting and file checks are configured for
[pre-commit](https://pre-commit.com).

## License

MIT, see `LICENSE`.

`tests/targets/evk407i/Drivers` contains the STM32F4 HAL driver (BSD-3-Clause)
and CMSIS (Apache-2.0) by STMicroelectronics and Arm. Their license files are
included in the respective directories.
