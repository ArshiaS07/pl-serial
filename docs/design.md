# Design

This document describes the structure of `pl-serial` and the semantics shared
by all functions of the API. The reference for individual functions is
`core/pl_serial.h`.

## Structure

```
application
    |  pl_serial.h
core            state, configuration checks, ring access
    |  pl_serial_backend.h
backend         platform-specific data transfer
    |
HAL, driver or operating system
```

| Target | Directory | Contents |
|---|---|---|
| `pl::serial` | `core/` | Platform-independent core |
| `pl::serial_posix` | `backends/posix/` | Linux: termios, one I/O thread per port |
| `pl::serial_stm32` | `backends/stm32/` | STM32F4: STM32Cube HAL, DMA in both directions |
| `pl::serial_avr` | `backends/avr/` | ATmega128A: one interrupt per character |

A backend is a constant function table and a context per port. Several
backends can be used in one program. The library allocates no memory; port,
context and ring storage are provided by the caller.

## Execution contexts

| Context | Receive ring | Transmit ring | Calls |
|---|---|---|---|
| Application | consumer | producer | all functions of `pl_serial.h` |
| Backend (interrupt or thread) | producer | consumer | notification callback |
| Notification callback, if it reads | consumer | - | `pl_serial_rx_count()`, `pl_serial_read()` |

The rings are lock-free with a single producer and a single consumer. All
functions of a port are therefore called from one application context. No
function blocks; blocking calls can be implemented on top of the API.

The notification callback may take the role of the consumer. While the port is
running, no other context may then read or discard received characters. This is
the way to determine when characters arrived: the callback takes the time, reads
them and passes both on. It runs in the backend context, so slow operations such
as writing a file belong to another context. `pl_serial_stats()` and
`pl_serial_fault()` may always be called in the callback.

A backend adds no characters to the receive ring while it calls the callback.
All characters that the callback finds arrived before the call, and reading
until none are left ends, even if the peer transmits faster than the callback
reads.

## Port states

```
             configure()            start()
initialized ------------> stopped ----------> running
                             ^                   |
                             +-------------------+
                                    stop()
```

- `pl_serial_configure()` clears both rings, because the character size may
  change. A failed call leaves the port unconfigured.
- `pl_serial_start()` clears both rings, the error counters and the fault
  state.
- After `pl_serial_stop()`, received characters can still be read. Queued
  characters are discarded; to transmit them, the application waits for
  `pl_serial_tx_idle()` first.
- A port can be stopped, configured and started any number of times.

## Data transfer

- Counts are in characters: `uint8_t` with 5 to 8 data bits, `uint16_t` with 9.
- `pl_serial_write()` and `pl_serial_read()` return the number of characters
  transferred. 0 indicates a full or an empty ring and is not an error. The
  application must repeat `pl_serial_write()` for the remaining characters.
- `pl_serial_write_all()` queues a block completely or not at all.
- `pl_serial_tx_discard()` clears the queue. Characters already passed to the
  hardware or its driver may still be transmitted, so the receiver can observe
  a truncated frame.
- A break requires an idle transmitter. No characters can be queued while it is
  active. The application controls its duration.

## Loss of characters

Losses detected by the library increment a counter and are reported by
`PL_SERIAL_EVENT_ERROR`:

| Location | Cause | Counter |
|---|---|---|
| Receive ring | Application reads too slowly; prevented by `flow_rx` | `RX_FULL`, number of characters |
| Linux: input queue of the kernel | I/O thread not executed in time | `OVERRUN`, once per read with a full queue |
| Linux: device | Driver does not empty the device in time | `OVERRUN`, if reported by the driver |
| STM32: DMA buffer | Interrupt served too late | `OVERRUN`, once per occurrence |
| STM32: data register | DMA controller delayed by more than one character | `OVERRUN`, once per occurrence |
| ATmega128A: receive buffer | Interrupt served more than two characters late | `OVERRUN`, once per occurrence |

The counters wrap at 65536. An application that evaluates the number of lost
characters must take snapshots often enough, at 921600 baud at least every
0.7 s.

Characters are discarded without being counted in the following cases:

| Case | Discarded characters |
|---|---|
| `pl_serial_configure()`, `pl_serial_start()` | Received and not read; received while the port was stopped |
| `pl_serial_stop()`, `pl_serial_tx_discard()` | Queued and not transmitted |
| Fault | Queued and not transmitted; not yet received from the device |
| RS-485 without `receive_own` | Arriving during a transmission |
| ATmega128A: `pl_serial_configure()` | Held by the USART and not yet transmitted, at most two |

Losses at the remote receiver cannot be detected by the port. They are
prevented by flow control or detected by the protocol.

## Configuration

Configurations are applied exactly or rejected with
`PL_SERIAL_ERR_UNSUPPORTED`. Backends verify the values accepted by the
platform. For example, the Linux driver of the CP2102 sets 115200 baud if
100000 is requested; this is detected and rejected.

Flow control is configured per direction, which allows asymmetric
configurations such as CTS without RTS where the platform supports them.

## Control of modem outputs

RTS and DTR are controlled either by the port or by the application:

| Condition | Control | `pl_serial_lines_set()` |
|---|---|---|
| Used by `flow_rx` or as RS-485 driver enable | Port | `PL_SERIAL_ERR_BUSY` |
| Otherwise | Application | Sets the level |
| Line not available | None | `PL_SERIAL_ERR_UNSUPPORTED` |

- Outputs controlled by the application are asserted by default. The level set
  by the application is retained across configuration changes and restarts, and
  while the port controls the line.
- RTS cannot be used for flow control and as RS-485 driver enable at the same
  time. The second configuration is rejected with `PL_SERIAL_ERR_BUSY`.
- If the RS-485 driver enable is a modem line, `pl_serial_rs485_set()` must be
  called before `pl_serial_configure()`. Otherwise `pl_serial_configure()`
  asserts the line and enables the RS-485 driver.

## Error counters

Line errors are counted per type and do not affect the return values of the
data functions. Applications compare two snapshots:

```c
pl_serial_stats_t before, after;

pl_serial_stats(&port, &before);
/* receive a frame */
pl_serial_stats(&port, &after);
uint16_t framing = (uint16_t)(after.count[PL_SERIAL_COUNT_FRAMING] -
                              before.count[PL_SERIAL_COUNT_FRAMING]);
```

An error is counted before the affected character becomes readable. The
counters do not identify the character. Without `PL_SERIAL_CAP_ERRORS_EXACT`,
several errors may be counted as one. Protocols that require data integrity
must use a checksum, since not all platforms report all errors.

## Faults

A fault indicates that the device no longer transfers data, for example after
a USB adapter was disconnected or a DMA transfer was rejected. The state is
retained until the next start, and `PL_SERIAL_EVENT_FAULT` is reported once.

- Received characters remain readable. Queued characters are not transmitted.
- `pl_serial_write()` returns 0 and `pl_serial_write_all()` returns false.
- `pl_serial_tx_idle()` may remain false. Waiting loops must check
  `pl_serial_fault()` as well.
- Recovery consists of stopping and restarting the port. Backends that open a
  device require it to be reopened and configured in between:

```c
pl_serial_stop(&port);
pl_serial_posix_close(&ctx);
if (pl_serial_posix_open(&ctx, path) == PL_SERIAL_OK &&
    pl_serial_configure(&port, &config) == PL_SERIAL_OK) {
    (void)pl_serial_start(&port);
}
```

Starting a reopened device without configuration is a programming error and
detected by an assertion. RS-485 mode, if used, must also be configured again.

## Events

| Event | Condition |
|---|---|
| `RX` | Characters were added to the receive ring |
| `RX_IDLE` | The line was idle for one character time after the last character |
| `TX_IDLE` | All queued characters were transmitted or discarded |
| `ERROR` | An error counter was incremented |
| `FAULT` | The port entered the fault state |
| `LINES` | A modem input changed |

Only the events requested with `pl_serial_callback_set()` are reported.

The state described by an event is visible to the application before the event
is reported. `RX_IDLE` requires `PL_SERIAL_CAP_RX_IDLE`.

## Linux backend

| Property | Behavior |
|---|---|
| RTS/CTS | Both directions only (`CRTSCTS`) |
| XON/XOFF | Per direction (`IXON`, `IXOFF`) |
| DTR/DSR | Not supported |
| DTR and RTS on open | Asserted by the kernel |
| Second program on the same device | Refused (`EBUSY`), except with `CAP_SYS_ADMIN` or if it was first |
| Characters with parity or framing errors | Read as 0 |
| Full receive ring, no receive flow control | Excess characters are discarded and counted as `RX_FULL` |
| Full receive ring, receive flow control | Characters remain in the kernel, which pauses the peer |
| Transmitter idle | Kernel output queue empty; USB adapter buffers are not included |
| Modem inputs | Sampled every 10 ms if `LINES` is requested, after other events have been reported |
| RS-485 | Kernel RS-485 mode, driver enable on RTS, delays in whole milliseconds |

Error counters depend on the kernel driver:

| Driver | Counters |
|---|---|
| `ftdi_sio`, `cdc-acm` | Supported |
| `cp210x` | Supported; some CP2102 devices report no errors, the counters remain 0 |
| `pl2303`, `ch341` | Not supported, `PL_SERIAL_CAP_ERRORS` is not set |

### Priority of the I/O thread

A character is reported when the I/O thread is executed. With the default policy
of Linux, the thread competes with all other threads, and the delay increases on
a busy system. A real-time policy reduces it. The I/O thread inherits policy and
priority from the thread that calls `pl_serial_start()`; the caller can restore
its own afterwards:

```c
const struct sched_param rt = {.sched_priority = 50};
struct sched_param       before;
int                      policy;

pthread_getschedparam(pthread_self(), &policy, &before);
if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &rt) != 0) {
    /* EPERM: RLIMIT_RTPRIO of the user is 0 */
}
status = pl_serial_start(&port);
pthread_setschedparam(pthread_self(), policy, &before);
```

- The permission is granted by the administrator, for example with the line
  `<user> - rtprio 50` in a file in `/etc/security/limits.d/`. It is effective
  after the next login.
- The I/O thread waits in `poll()` and requires processor time only for
  transfers and for the callback. With a real-time policy, a callback that does
  not return blocks a processor.
- Policy and priority are not a setting of the library, because their
  permissions and suitable values depend on the system.

Delay of 7019 packets of 24 bytes at 921600 baud, received through a CP2102 on
Linux 7.0, above the fastest packet of the run. One run of 15 s each:

| Processors | Policy | Mean | 99 % | Maximum |
|---|---|---|---|---|
| Idle | `SCHED_OTHER` | 0.62 ms | 1.20 ms | 1.36 ms |
| All 20 busy | `SCHED_OTHER` | 1.04 ms | 2.17 ms | 7.81 ms |
| All 20 busy | `SCHED_FIFO`, priority 10 | 0.57 ms | 1.08 ms | 2.98 ms |

### Input queue

The input queue of the kernel holds 4095 characters. When it is almost full, the
kernel stops the driver, and the device loses characters that no driver is
required to report. The I/O thread therefore reads the queue continuously and
counts one `OVERRUN` if it finds the limit exceeded. This requires the thread
to be suspended for approx. 40 ms at 921600 baud or 340 ms at 115200 baud.

## STM32 backend

| Property | Behavior |
|---|---|
| Baud rate | From 1/65535 to 1/16 of the UART clock, deviation at most 2.2%, see [Clock and baud rate](#clock-and-baud-rate) |
| Frame formats | 7E, 7O, 8N, 8E, 8O, 9N with 1 or 2 stop bits |
| RTS/CTS | Transmitter: if CTS is enabled in the generated configuration. Receiver: if a pin is assigned to RTS |
| Modem lines | GPIO pins, active low; inputs report changes by external interrupt |
| RS-485 | Driver enable on a GPIO pin; delays are not supported |
| Break | Received as framing error with character 0; transmission is not supported |
| Transmitter idle | Last stop bit transmitted (TC flag) |
| Idle line | Reported one character time after the last character |

### Clock and baud rate

The baud rate is the UART clock divided by an integer from 16 to 65535. The
nearest divider is used if it deviates by at most 2.2%, which is always the case
for rates below 1/23 of the clock.

| UART clock | Lowest rate | Highest rate | Common rates with a deviation above 1% |
|---|---|---|---|
| 16 MHz | 245 | 1000000 | 921600 (+2.1%) |
| 42 MHz | 641 | 2625000 | 2500000 (-1.2%) |
| 45 MHz | 687 | 2812500 | 1843200 (+1.7%), 2000000 (-2.2%) |
| 84 MHz | 1282 | 5250000 | 2500000 (-1.2%) |

The receiver tolerates a deviation of 3.3% between both ends of the line with 8
data and parity bits and of 3.0% with 9 (RM0090 Rev 23 section 30.3.5, table
146). The limit leaves 0.8% to the peer and to the clocks of both devices, which
is sufficient for crystals. The internal oscillator (HSI) is specified with 1%
at 25 degrees C and with 4% from -10 to 85 degrees C (STM32F407 datasheet,
table 34) and can exceed the tolerance on its own. The backend cannot detect
this.

### Reception

```
USART --DMA--> circular buffer --interrupt--> receive ring --> application
```

The DMA controller writes continuously. The half transfer, transfer complete
and idle line interrupts copy new characters into the ring;
`pl_serial_read()` and `pl_serial_rx_count()` do the same for characters that
have not caused an interrupt yet, except in the notification callback.

The DMA buffer is separate from the receive ring because the DMA controller
cannot be prevented from overwriting unread characters. To overwrite a character
that has not been copied, it must pass both the half and the end of the buffer
after the previous copy. The interrupt handler therefore copies first and then
checks whether the other of the two events is pending. This also covers a copy
that is interrupted by a handler of higher priority.

Half of the DMA buffer must hold the characters received during the longest
interrupt latency:

| Buffer | 115200 baud | 921600 baud |
|---|---|---|
| 64 bytes | 2.8 ms | 0.35 ms |
| 256 bytes | 11.1 ms | 1.39 ms |
| 1024 bytes | 44.4 ms | 5.56 ms |

The times are halved for characters that occupy two bytes: 9 data bits, or 8
data bits with parity.

### Interrupt handler

`pl_serial_stm32_irq_handler()` replaces `HAL_UART_IRQHandler()`, which aborts
reception on every parity, framing, noise or overrun error and thereby loses
characters. The replacement counts the error while the DMA transfer continues.
Initialization, DMA transfers and their interrupts remain with the HAL.

In STM32CubeMX, "Call HAL handler" is disabled for the interrupt of the UART
(NVIC, code generation), and the call is added to the handler in a user code
section. If the handler of the HAL is called nevertheless, the port enters the
fault state.

### Line errors

| Error | Detection | Counter |
|---|---|---|
| Parity | Parity bit of the received data, checked by the copy | Every character |
| Framing, noise, overrun | Status register | Once per interrupt |

The parity error flag of the USART is not used. It is cleared not only by
software, as described in RM0090 Rev 23 section 30.6.1, but also by a
transmission (ES0182 section 2.11.2) and by the next correct character. The
latter was measured on an STM32F407 of revision 2 in 1200 of 1200 cases. An
error would be missed if the interrupt is served more than one character later.
For the check, characters with 8 data bits and parity are transferred with 16
bits and occupy two bytes in the DMA buffer.

An error flag that is set in the same clock cycles as the status register is
read can be cleared without being visible. The interrupt remains pending in this
case. An interrupt without a cause is therefore counted as a framing error. The
error is not counted if another error or the idle line is being processed at that
moment, which requires an interrupt served more than one character late.

### Receive flow control

RTS of the UART indicates that its data register is full. The DMA controller
always empties the data register, so this signal would not pause the peer when
the receive ring is full. The backend therefore switches RTS itself, as a GPIO
output, according to the free space of the receive ring. The capacity of the DMA
buffer in characters is denoted by n: 256 bytes hold 256 characters, or 128 that
occupy two bytes.

| Free space | RTS |
|---|---|
| Less than 1.5 n | Released: the peer pauses |
| At least 2 n | Asserted: the peer transmits |
| In between | Unchanged |

RTS is updated by every copy and every `pl_serial_read()`. Up to n characters
can arrive between two copies: n/2 until the next interrupt and n/2 during its
maximum latency. At least n/2 then remain free for characters that the peer
transmits before it reacts to RTS. If it transmits more, they are stored as long
as there is space and counted as `RX_FULL` otherwise.

- The receive ring must hold at least 2 n characters. `pl_serial_start()`
  returns `PL_SERIAL_ERR_UNSUPPORTED` for a smaller ring.
- An application that waits for k characters before it reads them requires a
  ring of k + 2 n characters. In a smaller ring, RTS may be released before the
  characters have arrived, and neither side continues.
- RTS is released while the port is stopped and after a fault. Characters that
  the peer transmits nevertheless are discarded.
- RTS is configured as a GPIO output in STM32CubeMX, not as a signal of the
  UART. With the initial output level high, the peer is paused until the port is
  started.

### Transmit flow control

The UART checks CTS before every character. While CTS is released, the present
character is completed and up to two more remain in the UART. They cannot be
withdrawn:

- After `pl_serial_tx_discard()`, the transmitter is reported as idle once they
  have been transmitted, that is after the peer has asserted CTS.
- After `pl_serial_stop()`, they are transmitted when CTS is asserted, even if
  the port has been configured and started again in the meantime. They then
  precede the new characters. `HAL_UART_DeInit()` does not prevent this, but a
  reset of the UART between `pl_serial_stop()` and `pl_serial_configure()` does,
  for example `__HAL_RCC_USART3_FORCE_RESET()` followed by
  `__HAL_RCC_USART3_RELEASE_RESET()`.

### Timing

Measured between two STM32F407 at 168 MHz, compiled with `-Os`, with no other
interrupts than those of the port and SysTick. The smallest and largest values
of at least 24 samples are given in microseconds, with a resolution of 0.07 us.

| From | To | 115200 baud | 2625000 baud |
|---|---|---|---|
| Call of `pl_serial_write()` | Start bit | 5.1 to 13.7 | 4.9 to 5.4 |
| Last stop bit | `TX_IDLE` | 3.4 to 4.1 | 3.3 to 3.5 |
| Last stop bit received | `RX_IDLE`, in addition to one character time | 2.5 to 3.6 | 3.7 to 4.6 |
| RS-485 driver enable | Start bit | 1.9 to 10.6 | 1.9 to 2.4 |
| Last stop bit | RS-485 driver disable | 2.7 to 3.1 | 2.6 to 2.9 |

The start bit begins with the bit clock of the UART, which adds up to one bit
time. A change of a modem input is reported within 1.5 to 2.1 us, and within 6.5
us during a transfer in both directions at 2625000 baud.

The line is idle for one to two bit times between two DMA transfers. A transfer
ends at the end of the transmit ring or with the last character that was in the
ring at its start.

An output that switches fast can cause additional `LINES` events at an input
whose wire runs next to it. The lowest output speed in STM32CubeMX avoids this.

### Stopping and releasing the UART

`pl_serial_stop()` ends the transfers and leaves the UART initialized. To
release the UART and its pins, for example before entering a low-power mode, the
application stops the port and calls `HAL_UART_DeInit()`. The generated
initialization function and `pl_serial_configure()` make the port usable again.

## ATmega128A backend

| Property | Behavior |
|---|---|
| Baud rate | Deviation at most 2.2% |
| Frame formats | 5 to 9 data bits, no, even or odd parity, 1 or 2 stop bits, all combinations |
| RTS/CTS | Per direction, if the respective pin is assigned |
| Modem lines | Active low; outputs on any pin, inputs on the pins of INT0 to INT7 |
| RS-485 | Driver enable on any pin; delays are not supported |
| Break | Received as framing error with character 0; transmission is not supported |
| Transmitter idle | Last stop bit transmitted (TXC flag) |
| Idle line | Not reported; the USART does not detect it |

Section and table numbers refer to the ATmega128A datasheet, 8151J.

### Limitations

| Limitation | Effect | Remedy |
|---|---|---|
| 115200 baud at 8 MHz | Rejected: the deviation of 3.5% causes reception errors | 76800 baud, or a crystal of 7.3728, 14.7456 or 16 MHz |
| Deviation of 2.1%: 57600 baud at 8 MHz, 115200 baud at 16 MHz | Characters are corrupted if the peer is slower than permitted, see [Baud rate](#baud-rate). Errors at the peer are not counted by this port | Second stop bit, or a baud rate with a smaller deviation |
| One interrupt per character | High CPU load at high baud rates, see [Interrupts](#interrupts) | 38400 baud, or transfers in one direction at a time |
| Receive buffer of the USART holds two characters | Characters are lost if interrupts are disabled for too long, see [Interrupt latency](#interrupt-latency); counted as `OVERRUN` | Short interrupt handlers and callback |
| No detection of an idle line | `RX_IDLE` is not reported | Timer of the application, restarted by the event `RX` |
| No delays in RS-485 mode | The driver is enabled by the write that starts the transmission and disabled 26 to 31 us after the stop bit (measured at 8 MHz), later if other interrupts are being served | - |

The backend has been tested on an ATmega128A at 8 MHz: USART1 with all frame
formats at 38400 baud and with 8N1 from 1200 to 76800 baud, USART0 with 8N1 at
38400 and 57600 baud. Operation at other clock frequencies has not been tested,
only the selection of the baud rate divider.

### Interrupts

| Interrupt | Action |
|---|---|
| Receive complete | Stores one character, counts its errors, updates RTS |
| Data register empty | Passes the next character to the USART |
| Transmit complete | Enabled when the ring is empty; releases the RS-485 driver, reports `TX_IDLE` |
| INT0 to INT7 | Pauses or resumes the transmitter, reports `LINES` |

The application defines the vectors, so that a USART that is not used by the
library remains available to it. Longest execution times including entry and
exit, measured at 8 MHz with `-Os`, without assertions and without a callback:

| Interrupt | Cycles | Time |
|---|---|---|
| Receive complete | 440 | 55 us |
| Data register empty | 332 | 42 us |

A character occupies the CPU for the sum of both if data are transferred in both
directions:

| Baud rate | Receive | Transmit | Both | Remaining time per character |
|---|---|---|---|---|
| 38400 | 21% | 16% | 37% | 164 us |
| 57600 | 32% | 24% | 56% | 77 us |
| 76800 | 42% | 32% | 74% | 34 us |

The notification callback, other interrupts and the application share the
remaining time.

### Interrupt latency

The USART holds two received characters while a third one is being received
(section 25.7.4). A character is lost if interrupts remain disabled for longer
than two character times:

| Baud rate | Two characters (8N1) |
|---|---|
| 9600 | 2083 us |
| 38400 | 521 us |
| 76800 | 260 us |

The notification callback is executed with interrupts disabled and must be short
compared to these times. No characters are added to the receive ring during the
callback; those that arrive meanwhile are held by the USART. A callback that
takes too long is indicated by `OVERRUN`.

### Baud rate

The baud rate is the clock divided by 16 or, at double speed, by 8 times an
integer. Normal speed is used if its deviation is at most 1.5%, because its
receiver tolerates a larger deviation of the peer. Otherwise double speed is
used up to a deviation of 2.2%.

| Clock | 9600 | 19200 | 38400 | 57600 | 76800 | 115200 |
|---|---|---|---|---|---|---|
| 8 MHz | +0.2% | +0.2% | +0.2% | +2.1% | +0.2% | rejected (-3.5%) |
| 7.3728 MHz | 0 | 0 | 0 | 0 | 0 | 0 |
| 16 MHz | +0.2% | +0.2% | +0.2% | -0.8% | +0.2% | +2.1% |

A receiver requires that the transmitter is not much faster: in a continuous
stream with one stop bit, the next start bit must not begin before the stop bit
has been sampled. The transmitter may be faster than the receiver by:

| Data and parity bits | Normal speed | Double speed |
|---|---|---|
| 8 | 3.9% | 2.6% |
| 9 | 3.5% | 2.3% |
| 10 | 3.2% | 2.1% |

These values follow from the position of the samples and agree with measurements
with 8 and 9 bits. Those for double speed are lower than in table 25-3. A slower
transmitter is tolerated down to at least -3.3%.

The deviations of both devices add up. If this device transmits 2.1% too fast,
as at 57600 baud and 8 MHz, the baud rate of the peer may be lower than its
nominal value by at most:

| Data and parity bits | Peer with 16 samples per bit | Peer with 8 samples per bit |
|---|---|---|
| 8 | 1.7% | 0.4% |
| 9 | 1.3% | 0.2% |
| 10 | 1.0% | 0 |

A peer with an exact baud rate or with the same deviation can therefore be
connected. An AVR at 16 MHz and double speed deviates by -0.8% at 57600 baud and
loses characters. A second stop bit prevents this: it increases the tolerance to
4% with 8 data bits and 8 samples per bit.

### Flow control

The interrupt of CTS stops and restarts the transmitter. Up to two characters
that have already been passed to the USART are transmitted after CTS has been
released.

| Free space of the receive ring | RTS |
|---|---|
| Less than a quarter | Released: the peer pauses |
| At least half | Asserted: the peer transmits |
| In between | Unchanged |

The ring must hold at least 64 characters, so that at least 15 remain free for a
peer that transmits the contents of its FIFO after RTS has been released.

### Modem inputs

An external interrupt detects either rising or falling edges; a mode for both is
not specified (tables 17-1 and 17-3). The interrupt handler selects the edge
that ends the present level and then reads the level again, so that a change in
the meantime is not missed. A pulse that is shorter than the interrupt latency
is reported as one event.

The interrupt of an input is enabled while the port is running, and only if CTS
is used for flow control or `LINES` is requested. Otherwise, no vector has to be
defined. The levels can always be read with `pl_serial_lines_get()`.

### Stopping

`pl_serial_stop()` disables the receiver and the interrupts. Characters that the
USART has received remain readable, and those it has yet to transmit are
completed. The transmitter remains enabled, so that the line stays idle.

`pl_serial_configure()` changes the baud rate and the format immediately. A
character that is still being transmitted is corrupted (section 25.4). An
application that changes the configuration while it transmits therefore waits
for `pl_serial_tx_idle()` before it stops the port.
