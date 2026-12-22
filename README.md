# pl-serial

Serial ports in C with one API on microcontrollers and on the PC. A portable
core holds each port's settings and state; a backend per platform moves the
data. Received and sent data pass through the lock-free ring buffers of
[pl](https://github.com/ArshiaS07/pl), so no call waits for the line, and the
interrupt handler or I/O thread never waits for the application. The headers
serve C11 and C++20.

Status: in development. The core comes first, then the backends: Linux, STM32
through the HAL, Windows, ATmega128A.

## Build and test

Clone with `--recurse-submodules` (or run `git submodule update --init` in a
clone): `pl` and `embedded-tools` are in `external/`.

CMake 3.25 or later and Ninja. Each workflow preset configures, builds and,
where it says so, runs the tests:

```sh
cmake --workflow --preset host         # GCC, AddressSanitizer + UBSan, tests
cmake --workflow --preset host-clang   # Clang, the same
cmake --workflow --preset host-tsan    # GCC, ThreadSanitizer, tests
cmake --workflow --preset cortex-m4    # arm-none-eabi-gcc, STM32F4, build only
cmake --workflow --preset avr          # avr-gcc, ATmega128A, build only
cmake --workflow --preset stm32f407    # the tests on an STM32F407 board, through the debug probe and probe-rs
cmake --workflow --preset avr-sim      # the tests on an AVR in simavr (ATmega1284P)
cmake --workflow --preset tidy         # clang-tidy on every file
```

Formatting and file checks run on every commit through pre-commit
(`pre-commit install` once per clone).

## Licence

MIT (`LICENSE`).
