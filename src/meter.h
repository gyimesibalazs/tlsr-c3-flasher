// Test instrument for a target that runs on its own supply (firmware 0.32): the C3 measures the target's digital
// outputs, drives its inputs and gives it an analog voltage, while the target's own log comes in over the UART.
//
// Pins: the free power pins (GPIO 1, 3, 7, 10), the BOOT wire (GPIO 0), the reset wire (GPIO 6) and GPIO 20 (the
// JTAG TMS / sniff line B wire). A pin the meter has used is taken out of the power pins and the reset (meter_claimed()) until the C3
// restarts, so that no later reset or power command drives it against the target's output. Taking one power pin
// takes all four (they are usually joined on one wire): they all become inputs. So the meter cannot measure two
// signals on two power pins at the same time unless they are wired apart; GPIO 6 and 20 are separate wires.
// Do not use the meter on pins that are joined to the target's 3.3 V pad.
//
//   MEAS <ms> <pin> [<pin>]   both edges of up to two pins for <ms>; per pin the periods (rising to rising) and the
//                             high times, in CPU cycles (the clock is in the answer); up to 50 ms with interrupts
//                             off (about 50 ns resolution), longer with them on (slow signals, up to 3000 ms)
//   DOUT <pin> 0|1|z|u|d      drive a pin low / high, or release it (an input; u / d: with the C3's ~45 kOhm
//                             pull-up / pull-down)
//   DPULSE <pin> <n> <us>     n high pulses of <us> high and <us> low, the pin low before and after
//   DIN <pin>                 the level of a pin
//   AOUT <pin> <duty>|z       analog out: 78 kHz PWM, duty 0..1023 of the C3's 3.3 V, for an RC low-pass
//                             (10 kOhm + 1 uF: ripple below 5 mV, settled in 50 ms)
//   AIN <pin> [<n>]           the C3's ADC (GPIO 0, 1 or 3, 11 dB, calibrated): OK <mean mV x 10> <min> <max>;
//                             usable up to about 2.5 V
//   TLOG <baud> | TLOG | TLOG 0  the target's UART TX on the SWS wire into a buffer, without restarting the target;
//                             TLOG alone takes what came (OK <n> <base64>), TLOG 0 ends it
//   TRST [hi|lo|z]            restart the target on the reset wire only (never the power pins), with the BOOT wire
//                             held at the level given (default: open)
//   I2CS <addr> <sda> <scl> [<hz>] | I2CS 0   I2C slave on two meter pins (internal pull-ups on): a register
//                             device of 256 bytes; a write's first byte is the register pointer, the rest is stored
//                             from there; a read returns 32 bytes from the read base (SCL stretched meanwhile)
//   I2CSET <reg> <hex>        preset registers;  I2CGET <reg> <len>: read them back (what the master wrote)
//   I2CREAD <reg>             reads return 32 bytes from here (not from the pointer: see meter.cpp)
//   SER <baud> <format> <rx> <tx|-1> | SER 0   a UART on two meter pins, format 5..8 data bits, N / E / O, 1 / 2 stop
//                             bits (8E2); SERW <hex> sends, SERR: OK <n> <base64> received, SERERR: OK <parity
//                             errors> <framing errors> since the last SERERR
//   CAP <ms> <pin A> <pin B> [<wait ms> [irq]]  edge capture: waits for a change, then records up to 6000 changes
//                             of both pins for up to 50 ms with interrupts off (with "irq": on, up to 3000 ms, so
//                             that the C3's own I2C slave keeps answering); CAPR <first> <count>: the records, base64,
//                             5 bytes each (cycles since the start, little endian; levels: bit 0 A, bit 1 B)
//   I2CSTAT                   OK <writes> <reads> <bytes received> <length of the last write> <pointer>
#pragma once
#include <stdint.h>
#include <Stream.h>

// a MEAS / DOUT / DPULSE / DIN / AOUT / AIN / TLOG / TRST command: true when it was one of them (answered on host)
void meter_release_buffers();   // gives the CAP buffers back to the heap (the records are lost)
bool meter_command(Stream *host, int argc, char **argv);

uint32_t meter_claimed();          // pins (bit mask) the meter has used: not power pins any more
bool meter_tlog_on();
void meter_tlog_end();
