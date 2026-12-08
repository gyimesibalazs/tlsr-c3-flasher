// Test instrument for a target that runs on its own supply (firmware 0.32): the C3 measures the target's digital
// outputs, drives its inputs and gives it an analog voltage, while the target's own log comes in over the UART.
//
// Pins: the free power pins (GPIO 1, 3, 7, 10), the BOOT wire (GPIO 0), the reset wire (GPIO 6), GPIO 20 (the
// JTAG TMS / sniff line B wire) and the flasher's two target wires, GPIO 5 (the SWS wire) and GPIO 21 (the TX wire
// of the bridge, the Beken mode and TLOG). A pin the meter has used is taken out of the power pins and the reset
// (meter_claimed()) until MFREE or a restart of the C3, so that no later reset or power command drives it against
// the target's output. Taking one power pin takes all four (they are usually joined on one wire): they all become
// inputs. So the meter cannot measure two signals on two power pins at the same time unless they are wired apart;
// GPIO 6 and 20 are separate wires.
// Do not use the meter on pins that are joined to the target's 3.3 V pad.
//
// The two target wires are shared with the flasher's modes, which drive them:
//   GPIO 5   GPIO 4 holds the wire high through the series resistor and pulses it in every mode on the SWS wire,
//            the SWS mode the flasher is in from power-up included. When the meter takes GPIO 5, every such mode
//            ends (SWS, SWD, JTAG, SPI, WCH, Beken, bridge) and GPIO 4 becomes an input. While the meter has the
//            pin, the commands of those modes and SNIFF answer ERR.
//   GPIO 21  When the meter takes it, the modes that drive or set up the pin end (SWD, JTAG, SPI, Beken), and
//            their commands, BRIDGE and SNIFF answer ERR while the meter has it; the SWS mode and WCH go on.
// TLOG keeps working in both cases: it only listens on GPIO 5 (it switches that pin's pull-up on; DOUT 5 z takes
// the pull-up away again) and leaves GPIO 21 alone while that is a meter pin.
// MFREE gives every pin back without a restart. A restart of the C3 does so too, but it is not a quiet way:
// the C3's ROM and bootloader print their boot messages on GPIO 21 (push-pull, at every reset), and the flasher
// then resets the target and writes to the SWS wire for some seconds (through the resistor). When GPIO 21
// measures a push-pull output, put a resistor of 1 kOhm or more in series, so that a restart cannot drive against
// it.
//
//   MEAS <ms> <pin> [<pin>]   both edges of up to two pins for <ms>; per pin the periods (rising to rising) and the
//                             high times, in CPU cycles (the clock is in the answer); up to 50 ms with interrupts
//                             off (about 50 ns resolution), longer with them on (slow signals, up to 3000 ms)
//   DOUT <pin> 0|1|z|u|d      drive a pin low / high, or release it (an input; u / d: with the C3's ~45 kOhm
//                             pull-up / pull-down)
//   DPULSE <pin> <n> <us>     n high pulses of <us> high and <us> low, the pin low before and after
//   DIN <pin>                 the level of a pin
//   AOUT <pin> <duty>|z       analog out: 78 kHz PWM, duty 0..1023 of the C3's 3.3 V, for an RC low-pass
//                             (10 kOhm + 1 uF: ripple below 5 mV, settled in 50 ms). One pin at a time; another
//                             command that sets the pin up (DOUT, DPULSE, AIN, SER, I2CS) ends the PWM on it
//   AIN <pin> [<n>]           the C3's ADC (GPIO 0, 1 or 3, 11 dB, calibrated): OK <mean mV x 10> <min> <max>;
//                             usable up to about 2.5 V
//   TLOG <baud> | TLOG | TLOG 0  the target's UART TX on the SWS wire into a buffer, without restarting the target;
//                             TLOG alone takes what came (OK <n> <base64>), TLOG 0 ends it. Starting it ends
//                             whatever mode is on the SWS wire (the wire stays quiet, GPIO 4 an input); the
//                             flasher's next mode command (MODE, SWD, ...) ends the log and sets the wire up again
//   TRST [hi|lo|z]            restart the target on the reset wire only (never the power pins), with the BOOT wire
//                             held at the level given (default: open)
//   I2CS <addr> <sda> <scl> [<hz>] | I2CS 0   I2C slave on two meter pins (internal pull-ups on): a register
//                             device of 256 bytes; a write's first byte is the register pointer, the rest is stored
//                             from there; a read returns 32 bytes from the read base (SCL stretched meanwhile)
//   I2CSET <reg> <hex>        preset registers;  I2CGET <reg> <len>: read them back (what the master wrote)
//   I2CREAD <reg>             reads return 32 bytes from here (not from the pointer: see meter.cpp)
//   SER <baud> <format> <rx> <tx|-1> | SER 0   a UART on two meter pins, format 5..8 data bits, N / E / O, 1 / 2 stop
//                             bits (8E2); SERW <hex> sends, SERR: OK <n> <base64> received, SERERR: OK <parity
//                             errors> <framing errors> since the last SERERR. These count the UART's error
//                             interrupts, not bytes: bad bytes that arrive together can count once, and a break
//                             counts as framing errors. On UART1: starting it ends the Beken mode and the SWS
//                             mode's UART emulation (MODE sets that up again, which ends SER)
//   CAP <ms> <pin A> <pin B> [<wait ms> [irq]]  edge capture: waits for a change, then records up to 6000 changes
//                             of both pins for up to 50 ms with interrupts off (with "irq": on, up to 3000 ms, so
//                             that the C3's own I2C slave keeps answering); CAPR <first> <count>: the records, base64,
//                             5 bytes each (cycles since the start, little endian; levels: bit 0 A, bit 1 B)
//   I2CSTAT                   OK <writes> <reads> <bytes received> <length of the last write> <pointer>
//   MFREE                     the meter lets go of all its pins and ends TLOG, SER, I2CS and AOUT: the pins are
//                             inputs, then the reset wire, the power pins and the SWS mode are set up as at
//                             power-up (the target is not reset)
#pragma once
#include <stdint.h>
#include <Stream.h>

// a MEAS / DOUT / DPULSE / DIN / AOUT / AIN / TLOG / TRST command: true when it was one of them (answered on host)
void meter_release_buffers();   // gives the CAP buffers back to the heap (the records are lost)
bool meter_command(Stream *host, int argc, char **argv);

uint32_t meter_claimed();          // pins (bit mask) the meter has used: not power pins any more
bool meter_tlog_on();
void meter_tlog_end();             // ends the target log and SER
void meter_poll();                 // from the main loop: SER's error events

// What main.cpp does for the meter (set once at start):
//   take(pin)   before GPIO 5 or 21 becomes a meter pin, or (pin 5) before the target log starts to listen: the
//               modes that use the wire end. METER_TAKE_UART: SER is about to install its driver, the modes that
//               hold UART1 end.
//   back(pins)  after MFREE gave these pins (bit mask) back, all of them inputs: the flasher's own setup of them.
static const int METER_TAKE_UART = -1;
void meter_set_hooks(void (*take)(int pin), void (*back)(uint32_t pins));
