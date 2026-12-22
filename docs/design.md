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

A backend is a constant function table and a context per port. Several
backends can be used in one program. The library allocates no memory; port,
context and ring storage are provided by the caller.

## Execution contexts

| Context | Receive ring | Transmit ring | Calls |
|---|---|---|---|
| Application | consumer | producer | all functions of `pl_serial.h` |
| Backend (interrupt or thread) | producer | consumer | notification callback |

The rings are lock-free with a single producer and a single consumer. All
functions of a port are therefore called from one application context. No
function blocks; blocking calls can be implemented on top of the API.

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
- After `pl_serial_stop()`, received characters can still be read.

## Data transfer

- Counts are in characters: `uint8_t` with 5 to 8 data bits, `uint16_t` with 9.
- `pl_serial_write()` and `pl_serial_read()` return the number of characters
  transferred. 0 indicates a full or an empty ring and is not an error.
- `pl_serial_write_all()` queues a block completely or not at all.
- `pl_serial_tx_discard()` clears the queue. Characters already passed to the
  hardware or its driver may still be transmitted, so the receiver can observe
  a truncated frame.
- A break requires an idle transmitter. No characters can be queued while it is
  active. The application controls its duration.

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
counters do not identify the character. Protocols that require data integrity
must use a checksum, since not all platforms report all errors.

## Faults

A fault indicates that the device no longer transfers data, for example after
a USB adapter was disconnected or a DMA transfer was rejected. The state is
retained until the next start, and `PL_SERIAL_EVENT_FAULT` is reported once.

- Received characters remain readable. Queued characters are not transmitted.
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

The state described by an event is visible to the application before the event
is reported. `RX_IDLE` requires `PL_SERIAL_CAP_RX_IDLE`.

## Linux backend

| Property | Behavior |
|---|---|
| RTS/CTS | Both directions only (`CRTSCTS`) |
| XON/XOFF | Per direction (`IXON`, `IXOFF`) |
| DTR/DSR | Not supported |
| DTR and RTS on open | Asserted by the kernel |
| Characters with parity or framing errors | Read as 0 |
| Full receive ring | Characters remain in the kernel buffer; losses are counted as `OVERRUN` |
| Transmitter idle | Kernel output queue empty; USB adapter buffers are not included |
| Modem inputs | Sampled every 10 ms if a notification callback is set |
| RS-485 | Kernel RS-485 mode, driver enable on RTS, delays in whole milliseconds |

Error counters depend on the kernel driver:

| Driver | Counters |
|---|---|
| `ftdi_sio`, `cdc-acm` | Supported |
| `cp210x` | Supported; some CP2102 devices report no errors, the counters remain 0 |
| `pl2303`, `ch341` | Not supported, `PL_SERIAL_CAP_ERRORS` is not set |

## STM32 backend

| Property | Behavior |
|---|---|
| Baud rate | Up to 1/16 of the UART clock, deviation at most 1.5% |
| Frame formats | 7E, 7O, 8N, 8E, 8O, 9N with 1 or 2 stop bits |
| RTS/CTS | Transmitter only (CTS) |
| Modem lines | GPIO pins, active low; inputs report changes by external interrupt |
| RS-485 | Driver enable on a GPIO pin; delays are not supported |
| Break | Received as framing error with character 0; transmission is not supported |
| Transmitter idle | Last stop bit transmitted (TC flag) |
| Idle line | Reported one character time after the last character |

### Reception

```
USART --DMA--> circular buffer --interrupt--> receive ring --> application
```

The DMA controller writes continuously. The half transfer, transfer complete
and idle line interrupts copy new characters into the ring;
`pl_serial_read()` and `pl_serial_rx_count()` do the same for characters that
have not caused an interrupt yet.

The DMA buffer is separate from the receive ring because the DMA controller
cannot be prevented from overwriting unread characters. Losses are detected at
two points:

| Cause | Detection | Counter |
|---|---|---|
| Receive ring full | Excess characters are dropped by the copy | `RX_FULL`, exact |
| Interrupt served at least half a buffer late | Both DMA events are pending | `OVERRUN`, once per occurrence |

Half of the DMA buffer must therefore hold the characters received during the
longest interrupt latency:

| Buffer | 115200 baud | 921600 baud |
|---|---|---|
| 64 bytes | 2.8 ms | 0.35 ms |
| 256 bytes | 11.1 ms | 1.39 ms |
| 1024 bytes | 44.4 ms | 5.56 ms |

### Line errors

The HAL aborts reception on every parity, framing, noise or overrun error. The
backend counts the error, copies the characters received before the abort and
restarts reception. If the restart takes longer than one character:

- up to two characters after the affected one are lost, not all of which are
  counted;
- `PL_SERIAL_EVENT_RX_IDLE` may not be reported if the affected character is
  the last one of a frame. Protocols that detect the end of a frame by this
  event must also start their timeout at `PL_SERIAL_EVENT_ERROR`.

### Receive flow control

RTS indicates that the data register of the USART is full. The DMA controller
always empties the data register, so RTS would not pause the peer when the
receive ring is full. `flow_rx` is therefore rejected.
