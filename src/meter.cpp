#include "meter.h"

#include <Arduino.h>
#include <stdlib.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "esp_cpu.h"
#include <Wire.h>
#include "freertos/FreeRTOS.h"
#include "soc/gpio_reg.h"
#include "soc/uart_reg.h"
#include "config.h"
#include "tuart.h"

static uint32_t claimed = 0;
static bool tlog = false;
static int aout_pin = -1;
static const ledc_timer_t AOUT_TIMER = LEDC_TIMER_0;
static const ledc_channel_t AOUT_CH = LEDC_CHANNEL_0;

static void (*wire_take)(int pin) = NULL;
static void (*pins_back)(uint32_t pins) = NULL;

void meter_set_hooks(void (*take)(int pin), void (*back)(uint32_t pins)) {
  wire_take = take;
  pins_back = back;
}

// pins the meter may use: the power pins (target on its own supply), the reset wire (then no reset any more until
// MFREE), the JTAG TMS / sniff line B wire, and the flasher's two target wires: GPIO 5 (the SWS wire, which GPIO 4
// drives through the resistor in every mode that uses it, the SWS mode of power-up included) and GPIO 21 (the TX
// wire of the bridge, the Beken mode and TLOG). The modes on those two wires end when the meter takes the pin
// (release) and are refused by main.cpp while it has it.
static bool pin_ok(int pin) {
  return pin == PIN_BOOT || pin == 1 || pin == 3 || pin == 7 || pin == 10 || pin == PIN_RST || pin == PIN_SNIFF_B ||
         pin == PIN_BRIDGE_TX || pin == PIN_SWS_RX;
}

static const uint8_t power_pins[] = PWR_PINS;

// Only the first use resets a pin: later commands keep its state (an output level, a pull), so that the line does
// not float for a moment between two commands.
static void release(int pin) {
  if (claimed & (1u << pin)) return;
  // The target wires: what runs on the wire ends before the pin changes hands. A target log goes on: on GPIO 21
  // without its TX (its UART driver is restarted without the pin, so that it does not switch the output off
  // later), on GPIO 5 as the wire's only listener.
  if ((pin == PIN_SWS_RX || pin == PIN_BRIDGE_TX) && wire_take) wire_take(pin);
  if (pin == PIN_BRIDGE_TX) tuart_tx_use(false);
  claimed |= 1u << pin;
  gpio_reset_pin((gpio_num_t)pin);          // GPIO function, input, no pull
  pinMode(pin, INPUT);
  // the reset leaves a UART receiver connected: while the target log listens, the wire keeps the pull-up that makes
  // an undriven line read idle
  if (pin == PIN_SWS_RX && tuart_on()) gpio_pullup_en((gpio_num_t)pin);
}

// The power pins are usually joined on one wire (config.h): when the meter takes one of them, all of them stop
// being power pins and become inputs, so that the others cannot drive the signal the meter uses.
static void claim(int pin) {
  for (uint8_t p : power_pins) {
    if (p == pin) {
      for (uint8_t q : power_pins)
        if (q != pin) release(q);
      break;
    }
  }
  release(pin);
}

uint32_t meter_claimed() { return claimed; }

// The PWM leaves a pin that another command is about to set up, and the pin becomes an input: setting a pin up
// detaches the PWM signal from it (or, for a receiver, would leave the PWM driving it), and a later AOUT must
// configure the pin anew instead of only writing the duty.
static void aout_drop(int pin) {
  if (pin < 0 || aout_pin != pin) return;
  ledc_stop(LEDC_LOW_SPEED_MODE, AOUT_CH, 0);
  pinMode(pin, INPUT);
  aout_pin = -1;
}

// ---------------------------------------------------------------- MEAS

struct PinStat {
  uint32_t mask;
  uint32_t edges, n_per, n_hi;
  uint64_t per_sum, hi_sum;
  uint32_t per_min, per_max, hi_min, hi_max;
  uint32_t last_rise;
  bool have_rise, first_level;
};

static uint32_t n_phase = 0;
static int64_t phase_sum = 0;                // rising edge of pin B after pin A's last rising edge

static inline void IRAM_ATTR on_edge(PinStat &s, bool level, uint32_t t) {
  s.edges++;
  if (level) {
    if (s.have_rise) {
      uint32_t p = t - s.last_rise;
      s.n_per++;
      s.per_sum += p;
      if (p < s.per_min) s.per_min = p;
      if (p > s.per_max) s.per_max = p;
    }
    s.last_rise = t;
    s.have_rise = true;
  } else if (s.have_rise) {
    uint32_t h = t - s.last_rise;
    s.n_hi++;
    s.hi_sum += h;
    if (h < s.hi_min) s.hi_min = h;
    if (h > s.hi_max) s.hi_max = h;
  }
}

// Polls the GPIO input register and stamps every change with the cycle counter. With interrupts off nothing
// delays a poll, so the resolution is one loop pass; with them on an interrupt can delay an edge by some µs.
static void IRAM_ATTR sample(PinStat *st, int n, uint32_t cycles, bool irq_off) {
  uint32_t mask = 0;
  for (int i = 0; i < n; i++) mask |= st[i].mask;
  if (irq_off) portDISABLE_INTERRUPTS();
  uint32_t prev = REG_READ(GPIO_IN_REG) & mask;
  for (int i = 0; i < n; i++) st[i].first_level = (prev & st[i].mask) != 0;
  const uint32_t t0 = esp_cpu_get_cycle_count();
  uint32_t t = t0;
  while (t - t0 < cycles) {
    uint32_t v = REG_READ(GPIO_IN_REG) & mask;
    t = esp_cpu_get_cycle_count();
    uint32_t ch = v ^ prev;
    if (!ch) continue;
    prev = v;
    for (int i = 0; i < n; i++) {
      if (!(ch & st[i].mask)) continue;
      bool lvl = (v & st[i].mask) != 0;
      if (n == 2 && i == 1 && lvl && st[0].have_rise) {
        phase_sum += (int32_t)(t - st[0].last_rise);
        n_phase++;
      }
      on_edge(st[i], lvl, t);
    }
  }
  if (irq_off) portENABLE_INTERRUPTS();
}

static void cmd_meas(Stream *host, int argc, char **argv) {
  uint32_t ms = strtoul(argv[1], NULL, 0);
  if (argc < 3 || argc > 4 || ms < 1 || ms > 3000) {
    host->printf("ERR MEAS <ms 1..3000> <pin> [<pin>]\n");
    return;
  }
  PinStat st[2];
  int n = argc - 2;
  for (int i = 0; i < n; i++) {
    int pin = atoi(argv[2 + i]);
    if (!pin_ok(pin)) {
      host->printf("ERR pin %d: use %d, 1, 3, %d, 7, 10, 5, 21 or %d\n", pin, PIN_BOOT, PIN_RST, PIN_SNIFF_B);
      return;
    }
    claim(pin);
    memset(&st[i], 0, sizeof(st[i]));
    st[i].mask = 1u << pin;
    st[i].per_min = st[i].hi_min = UINT32_MAX;
  }
  if (n == 2 && st[0].mask == st[1].mask) n = 1;
  phase_sum = 0;
  n_phase = 0;
  const uint32_t hz = (uint32_t)getCpuFrequencyMhz() * 1000000u;
  host->flush();
  sample(st, n, (uint32_t)((uint64_t)hz * ms / 1000), ms <= 50);
  // OK <cycle hz> then per pin: <pin> <first level> <edges> <periods> <sum> <min> <max> <highs> <sum> <min> <max>,
  // then for two pins: <phase count> <phase sum> (pin B's rising edges after pin A's)
  host->printf("OK %u", (unsigned)hz);
  for (int i = 0; i < n; i++) {
    PinStat &s = st[i];
    host->printf(" %d %d %u %u %llu %u %u %u %llu %u %u", __builtin_ctz(s.mask), s.first_level ? 1 : 0,
                 (unsigned)s.edges, (unsigned)s.n_per, (unsigned long long)s.per_sum,
                 (unsigned)(s.n_per ? s.per_min : 0), (unsigned)s.per_max, (unsigned)s.n_hi,
                 (unsigned long long)s.hi_sum, (unsigned)(s.n_hi ? s.hi_min : 0), (unsigned)s.hi_max);
  }
  if (n == 2) host->printf(" %u %lld", (unsigned)n_phase, (long long)phase_sum);
  host->printf("\n");
}

// ---------------------------------------------------------------- CAP: edge capture of two pins

static const int CAP_MAX = 6000;
// from the heap at the first CAP (30 kB), given back by meter_release_buffers() (the BLE stack needs the room)
static uint32_t *cap_t = NULL;             // cycles since the capture started
static uint8_t *cap_v = NULL;              // bit 0: pin A, bit 1: pin B
static int cap_n = 0;

static int IRAM_ATTR cap_run(uint32_t ma, uint32_t mb, uint32_t wait_cycles, uint32_t cycles, uint8_t *first,
                             bool *overflow, bool irq_on) {
  const uint32_t mask = ma | mb;
  uint32_t prev = REG_READ(GPIO_IN_REG) & mask;
  uint32_t w0 = esp_cpu_get_cycle_count();
  while (wait_cycles && esp_cpu_get_cycle_count() - w0 < wait_cycles && (REG_READ(GPIO_IN_REG) & mask) == prev) {}
  // the levels before the change that ended the wait: that change is the first record
  *first = ((prev & ma) ? 1 : 0) | ((prev & mb) ? 2 : 0);
  if (!irq_on) portDISABLE_INTERRUPTS();
  const uint32_t t0 = esp_cpu_get_cycle_count();
  int n = 0;
  uint32_t t = t0;
  *overflow = false;
  while (t - t0 < cycles) {
    uint32_t v = REG_READ(GPIO_IN_REG) & mask;
    t = esp_cpu_get_cycle_count();
    if (v == prev) continue;
    prev = v;
    if (n == CAP_MAX) {
      *overflow = true;
      break;
    }
    cap_t[n] = t - t0;
    cap_v[n++] = ((v & ma) ? 1 : 0) | ((v & mb) ? 2 : 0);
  }
  if (!irq_on) portENABLE_INTERRUPTS();
  return n;
}

// CAP <ms> <pin A> <pin B> [<wait ms> [irq]]: waits up to <wait ms> (interrupts on) for a change on either pin,
// then records every change for <ms>: with interrupts off (up to 50 ms), or with "irq" with them on (up to 3000 ms;
// an interrupt can then delay or merge edges, but the C3's own I2C slave keeps working: a bus the C3 stretches has
// no edges to miss meanwhile). OK <cycle hz> <changes> <first levels> <overflow>.
static void cmd_cap(Stream *host, int argc, char **argv) {
  uint32_t ms = argc > 1 ? strtoul(argv[1], NULL, 0) : 0, wait = argc > 4 ? strtoul(argv[4], NULL, 0) : 0;
  int a = argc > 2 ? atoi(argv[2]) : -1, b = argc > 3 ? atoi(argv[3]) : -1;
  bool irq_on = argc > 5 && !strcmp(argv[5], "irq");
  if (argc < 4 || ms < 1 || ms > (irq_on ? 3000u : 50u) || wait > 3000 || !pin_ok(a) || !pin_ok(b) || a == b) {
    host->printf("ERR CAP <ms 1..50 | 1..3000 with irq> <pin A> <pin B> [<wait ms 0..3000> [irq]]\n");
    return;
  }
  if (!cap_t) {
    cap_t = (uint32_t *)malloc(CAP_MAX * sizeof(uint32_t));
    cap_v = (uint8_t *)malloc(CAP_MAX);
    if (!cap_t || !cap_v) {
      meter_release_buffers();
      host->printf("ERR no memory for the capture\n");
      return;
    }
  }
  if (!(claimed & (1u << a))) claim(a);
  if (!(claimed & (1u << b))) claim(b);
  const uint32_t hz = (uint32_t)getCpuFrequencyMhz() * 1000000u;
  host->flush();
  uint8_t first;
  bool over;
  cap_n = cap_run(1u << a, 1u << b, (uint32_t)((uint64_t)hz * wait / 1000), (uint32_t)((uint64_t)hz * ms / 1000),
                  &first, &over, irq_on);
  host->printf("OK %u %d %u %d\n", (unsigned)hz, cap_n, (unsigned)first, over ? 1 : 0);
}

static void reply_b64(Stream *host, const uint8_t *d, int n);

void meter_release_buffers() {
  free(cap_t);
  free(cap_v);
  cap_t = NULL;
  cap_v = NULL;
  cap_n = 0;
}

// CAPR <first> <count 1..200>: records as base64, 5 bytes each: time (cycles, little endian), levels
static void cmd_capr(Stream *host, int argc, char **argv) {
  int first = argc > 1 ? atoi(argv[1]) : -1, cnt = argc > 2 ? atoi(argv[2]) : 0;
  if (argc != 3 || first < 0 || cnt < 1 || cnt > 200) {
    host->printf("ERR CAPR <first> <count 1..200>\n");
    return;
  }
  if (!cap_t || first >= cap_n) cnt = 0;      // compared without adding: first may be near the top of int
  else if (cnt > cap_n - first) cnt = cap_n - first;
  static uint8_t buf[200 * 5];
  for (int i = 0; i < cnt; i++) {
    uint32_t t = cap_t[first + i];
    buf[i * 5] = t;
    buf[i * 5 + 1] = t >> 8;
    buf[i * 5 + 2] = t >> 16;
    buf[i * 5 + 3] = t >> 24;
    buf[i * 5 + 4] = cap_v[first + i];
  }
  reply_b64(host, buf, cnt * 5);
}

// ---------------------------------------------------------------- digital

static void cmd_dout(Stream *host, int argc, char **argv) {
  int pin = argc > 1 ? atoi(argv[1]) : -1;
  if (argc != 3 || !pin_ok(pin)) {
    host->printf("ERR DOUT <pin> 0|1|z|u|d\n");
    return;
  }
  claim(pin);
  aout_drop(pin);
  if (argv[2][0] == 'z') {
    pinMode(pin, INPUT);
  } else if (argv[2][0] == 'u' || argv[2][0] == 'd') {
    pinMode(pin, argv[2][0] == 'u' ? INPUT_PULLUP : INPUT_PULLDOWN);
  } else {
    digitalWrite(pin, argv[2][0] == '1' ? HIGH : LOW);
    pinMode(pin, OUTPUT);
  }
  host->printf("OK\n");
}

static void cmd_dpulse(Stream *host, int argc, char **argv) {
  int pin = argc > 1 ? atoi(argv[1]) : -1;
  uint32_t n = argc > 2 ? strtoul(argv[2], NULL, 0) : 0, us = argc > 3 ? strtoul(argv[3], NULL, 0) : 0;
  if (argc != 4 || !pin_ok(pin) || n < 1 || n > 100000 || us < 1 || us > 1000000 || (uint64_t)n * us > 4000000) {
    host->printf("ERR DPULSE <pin> <n> <us> (n x us up to 4 s)\n");
    return;
  }
  claim(pin);
  aout_drop(pin);
  digitalWrite(pin, LOW);
  pinMode(pin, OUTPUT);
  for (uint32_t i = 0; i < n; i++) {
    digitalWrite(pin, HIGH);
    delayMicroseconds(us);
    digitalWrite(pin, LOW);
    delayMicroseconds(us);
    if (!(i & 1023)) yield();
  }
  host->printf("OK\n");
}

static void cmd_din(Stream *host, int argc, char **argv) {
  int pin = argc > 1 ? atoi(argv[1]) : -1;
  if (argc != 2 || !pin_ok(pin)) {
    host->printf("ERR DIN <pin>\n");
    return;
  }
  if (!(claimed & (1u << pin))) claim(pin);
  host->printf("OK %d\n", (int)((REG_READ(GPIO_IN_REG) >> pin) & 1));
}

// ---------------------------------------------------------------- analog

static const uint32_t AOUT_HZ = 78125;      // 80 MHz / 1024: 10 bits

static void cmd_aout(Stream *host, int argc, char **argv) {
  int pin = argc > 1 ? atoi(argv[1]) : -1;
  if (argc != 3 || !pin_ok(pin)) {
    host->printf("ERR AOUT <pin> <duty 0..1023>|z\n");
    return;
  }
  if (argv[2][0] == 'z') {                   // the PWM stops only when it is on this pin
    claim(pin);
    aout_drop(pin);
    host->printf("OK\n");
    return;
  }
  uint32_t duty = strtoul(argv[2], NULL, 0);
  if (duty > 1023) {
    host->printf("ERR duty 0..1023\n");
    return;
  }
  claim(pin);
  if (aout_pin != pin) {
    aout_drop(aout_pin);                     // one channel: the PWM moves to this pin
    ledc_timer_config_t tc = {};
    tc.speed_mode = LEDC_LOW_SPEED_MODE;
    tc.duty_resolution = LEDC_TIMER_10_BIT;
    tc.timer_num = AOUT_TIMER;
    tc.freq_hz = AOUT_HZ;
    tc.clk_cfg = LEDC_AUTO_CLK;
    ledc_channel_config_t cc = {};
    cc.gpio_num = pin;
    cc.speed_mode = LEDC_LOW_SPEED_MODE;
    cc.channel = AOUT_CH;
    cc.timer_sel = AOUT_TIMER;
    cc.duty = duty;
    if (ledc_timer_config(&tc) != ESP_OK || ledc_channel_config(&cc) != ESP_OK) {
      host->printf("ERR LEDC setup failed\n");
      return;
    }
    aout_pin = pin;
  }
  ledc_set_duty(LEDC_LOW_SPEED_MODE, AOUT_CH, duty);
  ledc_update_duty(LEDC_LOW_SPEED_MODE, AOUT_CH);
  host->printf("OK\n");
}

static void cmd_ain(Stream *host, int argc, char **argv) {
  int pin = argc > 1 ? atoi(argv[1]) : -1;
  uint32_t n = argc > 2 ? strtoul(argv[2], NULL, 0) : 64;
  if (argc < 2 || argc > 3 || (pin != 0 && pin != 1 && pin != 3) || n < 1 || n > 4096) {
    host->printf("ERR AIN 0|1|3 [<n 1..4096>]\n");
    return;
  }
  if (!(claimed & (1u << pin))) claim(pin);
  aout_drop(pin);
  analogSetPinAttenuation(pin, ADC_11db);
  uint64_t sum = 0;
  uint32_t lo = UINT32_MAX, hi = 0;
  for (uint32_t i = 0; i < n; i++) {
    uint32_t v = analogReadMilliVolts(pin);
    sum += v;
    if (v < lo) lo = v;
    if (v > hi) hi = v;
  }
  // OK <mean mV x 10> <min mV> <max mV>
  host->printf("OK %u %u %u\n", (unsigned)((sum * 10 + n / 2) / n), (unsigned)lo, (unsigned)hi);
}

// ---------------------------------------------------------------- target log and reset

static void reply_b64(Stream *host, const uint8_t *d, int n) {
  static const char tb[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  host->printf("OK %d ", n);
  char q[4];
  for (int i = 0; i < n; i += 3) {
    uint32_t v = (uint32_t)d[i] << 16;
    if (i + 1 < n) v |= (uint32_t)d[i + 1] << 8;
    if (i + 2 < n) v |= d[i + 2];
    q[0] = tb[(v >> 18) & 63];
    q[1] = tb[(v >> 12) & 63];
    q[2] = i + 1 < n ? tb[(v >> 6) & 63] : '=';
    q[3] = i + 2 < n ? tb[v & 63] : '=';
    host->write((const uint8_t *)q, 4);
  }
  host->printf("\n");
}

bool meter_tlog_on() { return tlog && tuart_on(); }

static void ser_end();

// the target log and SER share UART1 with the bridge, the Beken mode, the logger and the SWS mode's UART, the
// target log also the SWS wire with every mode: main.cpp ends both before any of those starts
void meter_tlog_end() {
  ser_end();
  if (!tlog) return;
  tlog = false;
  tuart_end();
}

static void cmd_tlog(Stream *host, int argc, char **argv) {
  if (argc > 2) {
    host->printf("ERR TLOG [<baud> | 0]\n");
    return;
  }
  if (argc == 2) {
    uint32_t baud = strtoul(argv[1], NULL, 0);
    meter_tlog_end();
    ser_end();
    if (!baud) {
      host->printf("OK\n");
      return;
    }
    if (baud < 1200 || baud > 5000000) {
      host->printf("ERR baud 1200..5000000\n");
      return;
    }
    if (wire_take) wire_take(PIN_SWS_RX);    // nothing else on the SWS wire or on UART1 while the log listens
    if (!tuart_begin(baud, 16384, 256, "target log")) {
      host->printf("ERR UART driver install failed\n");
      return;
    }
    tlog = true;
    host->printf("OK\n");
    return;
  }
  if (!meter_tlog_on()) {
    tlog = false;
    host->printf("ERR no target log: TLOG <baud> first\n");
    return;
  }
  static uint8_t buf[1536];
  int n = tuart_read(buf, sizeof(buf), 0);
  reply_b64(host, buf, n);
}

static void cmd_trst(Stream *host, int argc, char **argv) {
  if (claimed & ((1u << PIN_RST) | (1u << PIN_BOOT))) {
    host->printf("ERR the reset or BOOT wire is a meter pin now (MFREE gives it back)\n");
    return;
  }
  const char *b = argc > 1 ? argv[1] : "z";
  if (!strcmp(b, "hi") || !strcmp(b, "lo")) {
    digitalWrite(PIN_BOOT, b[0] == 'h' ? HIGH : LOW);
    pinMode(PIN_BOOT, OUTPUT);
  } else {
    pinMode(PIN_BOOT, INPUT);
  }
  digitalWrite(PIN_RST, LOW);
  delay(50);
  digitalWrite(PIN_RST, HIGH);              // open drain: released
  host->printf("OK\n");
}

// ---------------------------------------------------------------- I2C slave

// A register device: a write sets the register pointer with its first byte and stores the rest from there on. A
// read returns 32 bytes from the read base (I2CREAD, default 0), not from the pointer: after a write without STOP
// (a register read with repeated START) the C3's slave driver hands the written bytes over only at the end of the
// transaction, after the read was answered, so the pointer would be one transaction late. Check the register byte
// the master sends with CAP instead. The C3 stretches SCL until the answer is in its FIFO.
static uint8_t i2c_regs[256];
static uint8_t i2c_ptr = 0;               // the callbacks run in the slave driver's task, not an ISR
static uint8_t i2c_read_base = 0;
static uint32_t i2c_writes = 0, i2c_reads = 0, i2c_bytes_in = 0, i2c_last_len = 0;
static bool i2c_on = false;

static void i2c_on_receive(int n) {
  i2c_writes++;
  i2c_last_len = n;
  bool first = true;
  while (Wire.available()) {
    uint8_t b = Wire.read();
    i2c_bytes_in++;
    if (first) i2c_ptr = b;
    else i2c_regs[i2c_ptr++] = b;
    first = false;
  }
}

static void i2c_on_request() {
  i2c_reads++;
  uint8_t buf[32];
  for (int i = 0; i < 32; i++) buf[i] = i2c_regs[(uint8_t)(i2c_read_base + i)];
  Wire.write(buf, sizeof(buf));
}

static void cmd_i2cs(Stream *host, int argc, char **argv) {
  uint32_t addr = argc > 1 ? strtoul(argv[1], NULL, 0) : 0;
  if (argc == 2 && addr == 0) {
    if (i2c_on) Wire.end();
    i2c_on = false;
    host->printf("OK\n");
    return;
  }
  int sda = argc > 2 ? atoi(argv[2]) : -1, scl = argc > 3 ? atoi(argv[3]) : -1;
  uint32_t hz = argc > 4 ? strtoul(argv[4], NULL, 0) : 100000;
  if (argc < 4 || addr < 8 || addr > 0x77 || !pin_ok(sda) || !pin_ok(scl) || sda == scl) {
    host->printf("ERR I2CS <addr 0x08..0x77> <sda> <scl> [<hz>] | I2CS 0\n");
    return;
  }
  claim(sda);
  claim(scl);
  aout_drop(sda);
  aout_drop(scl);
  if (i2c_on) Wire.end();
  Wire.onReceive(i2c_on_receive);
  Wire.onRequest(i2c_on_request);
  if (!Wire.begin((uint8_t)addr, sda, scl, hz)) {   // slave; the driver turns the pins' pull-ups on
    host->printf("ERR I2C slave start failed\n");
    return;
  }
  i2c_on = true;
  i2c_writes = i2c_reads = i2c_bytes_in = i2c_last_len = 0;
  host->printf("OK\n");
}

static int hexval(char c) { return c <= '9' ? c - '0' : (c | 0x20) - 'a' + 10; }

static void cmd_i2cset(Stream *host, int argc, char **argv) {
  if (argc != 3 || strlen(argv[2]) % 2) {
    host->printf("ERR I2CSET <reg> <hex>\n");
    return;
  }
  uint8_t r = strtoul(argv[1], NULL, 0);
  for (const char *p = argv[2]; *p; p += 2) i2c_regs[r++] = hexval(p[0]) << 4 | hexval(p[1]);
  host->printf("OK\n");
}

static void cmd_i2cget(Stream *host, int argc, char **argv) {
  uint32_t r = argc > 1 ? strtoul(argv[1], NULL, 0) : 0, n = argc > 2 ? strtoul(argv[2], NULL, 0) : 0;
  if (argc != 3 || n < 1 || n > 256) {
    host->printf("ERR I2CGET <reg> <len>\n");
    return;
  }
  host->printf("OK ");
  for (uint32_t i = 0; i < n; i++) host->printf("%02x", i2c_regs[(uint8_t)(r + i)]);
  host->printf("\n");
}

// ---------------------------------------------------------------- SER: a UART on any two meter pins

// SER <baud> <format> <rx pin> <tx pin> (format: data bits 5..8, parity N / E / O, stop bits 1 / 2, e.g. 8E2;
// tx pin -1: receive only), SER 0: off. SERW <hex>: send, SERR: what came (OK <n> <base64>), SERERR: parity and
// framing errors since the last SERERR. Uses UART1 like the target log: TLOG ends it, and so does every mode
// switch of the flasher.
// The errors are the driver's error events, one per interrupt: bad bytes that arrive together count once, and a
// break shows up as framing errors. The driver puts an event for every piece of received data into the same queue
// and drops events when it is full, so the queue is emptied from the main loop (meter_poll), not only by SERR /
// SERERR.
static const uart_port_t SER_UART = UART_NUM_1;
static const int SER_EVENTS = 64;            // what gathers while a command keeps the loop busy
static bool ser_on = false;
static uint32_t ser_parity_err = 0, ser_frame_err = 0;   // counted from the event queue in the command task
static QueueHandle_t ser_queue = NULL;

static void ser_end() {
  if (!ser_on) return;
  ser_on = false;
  if (uart_is_driver_installed(SER_UART)) uart_driver_delete(SER_UART);
  ser_queue = NULL;
}

static void ser_take_events() {
  uart_event_t ev;
  while (ser_queue && xQueueReceive(ser_queue, &ev, 0) == pdTRUE) {
    if (ev.type == UART_PARITY_ERR) ser_parity_err++;
    else if (ev.type == UART_FRAME_ERR) ser_frame_err++;
  }
}

void meter_poll() {
  if (ser_on) ser_take_events();
}

static void cmd_ser(Stream *host, int argc, char **argv) {
  uint32_t baud = argc > 1 ? strtoul(argv[1], NULL, 0) : 0;
  if (argc == 2 && baud == 0) {
    ser_end();
    host->printf("OK\n");
    return;
  }
  const char *f = argc > 2 ? argv[2] : "";
  int rx = argc > 3 ? atoi(argv[3]) : -1, tx = argc > 4 ? atoi(argv[4]) : -1;
  if (argc != 5 || baud < 300 || baud > 5000000 || strlen(f) != 3 || f[0] < '5' || f[0] > '8' ||
      !strchr("NEO", f[1]) || (f[2] != '1' && f[2] != '2') || !pin_ok(rx) || (tx != -1 && !pin_ok(tx)) || rx == tx) {
    host->printf("ERR SER <baud> <5..8><N|E|O><1|2> <rx pin> <tx pin|-1> | SER 0\n");
    return;
  }
  meter_tlog_end();                          // also ends a SER before
  if (wire_take) wire_take(METER_TAKE_UART);
  claim(rx);
  if (tx >= 0) claim(tx);
  aout_drop(rx);
  aout_drop(tx);
  uart_config_t cfg = {};
  cfg.baud_rate = (int)baud;
  cfg.data_bits = (uart_word_length_t)(f[0] - '5');   // UART_DATA_5_BITS = 0 .. UART_DATA_8_BITS = 3
  cfg.parity = f[1] == 'E' ? UART_PARITY_EVEN : f[1] == 'O' ? UART_PARITY_ODD : UART_PARITY_DISABLE;
  cfg.stop_bits = f[2] == '2' ? UART_STOP_BITS_2 : UART_STOP_BITS_1;
  cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
  cfg.source_clk = UART_SCLK_DEFAULT;
  if (uart_driver_install(SER_UART, 8192, 1024, SER_EVENTS, &ser_queue, 0) != ESP_OK) {
    ser_queue = NULL;
    host->printf("ERR UART driver install failed\n");
    return;
  }
  uart_param_config(SER_UART, &cfg);
  uart_set_pin(SER_UART, tx >= 0 ? tx : UART_PIN_NO_CHANGE, rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
  gpio_pullup_en((gpio_num_t)rx);
  uart_flush_input(SER_UART);
  uart_enable_intr_mask(SER_UART, UART_FRM_ERR_INT_ENA);   // not among the interrupts the driver enables itself
  ser_parity_err = ser_frame_err = 0;
  ser_on = true;
  host->printf("OK\n");
}

static void cmd_serw(Stream *host, int argc, char **argv) {
  if (!ser_on || argc != 2 || strlen(argv[1]) % 2 || strlen(argv[1]) > 1024) {
    host->printf("ERR SERW <hex> (after SER)\n");
    return;
  }
  static uint8_t buf[512];
  int n = 0;
  for (const char *p = argv[1]; *p; p += 2) buf[n++] = hexval(p[0]) << 4 | hexval(p[1]);
  uart_write_bytes(SER_UART, (const char *)buf, n);
  uart_wait_tx_done(SER_UART, pdMS_TO_TICKS(2000));
  ser_take_events();                         // an answer may have come in meanwhile
  host->printf("OK %d\n", n);
}

static void cmd_serr(Stream *host) {
  if (!ser_on) {
    host->printf("ERR no SER\n");
    return;
  }
  ser_take_events();
  static uint8_t buf[1536];
  int n = uart_read_bytes(SER_UART, buf, sizeof(buf), 0);
  if (n < 0) n = 0;
  reply_b64(host, buf, n);
}

// MFREE: the meter lets go of everything it holds; the pins are the flasher's again
static void cmd_mfree(Stream *host) {
  meter_tlog_end();                          // the target log and SER
  if (i2c_on) Wire.end();
  i2c_on = false;
  aout_drop(aout_pin);
  const uint32_t pins = claimed;
  for (int pin = 0; pin < 32; pin++) {
    if (!(pins & (1u << pin))) continue;
    gpio_reset_pin((gpio_num_t)pin);
    pinMode(pin, INPUT);
  }
  claimed = 0;
  tuart_tx_use(true);
  if (pins_back) pins_back(pins);            // reset wire, power pins and the SWS mode as at power-up
  host->printf("OK\n");
}

bool meter_command(Stream *host, int argc, char **argv) {
  const char *c = argv[0];
  if (!strcmp(c, "MEAS")) {
    if (argc < 2) host->printf("ERR MEAS <ms> <pin> [<pin>]\n");
    else cmd_meas(host, argc, argv);
  } else if (!strcmp(c, "DOUT")) {
    cmd_dout(host, argc, argv);
  } else if (!strcmp(c, "DPULSE")) {
    cmd_dpulse(host, argc, argv);
  } else if (!strcmp(c, "DIN")) {
    cmd_din(host, argc, argv);
  } else if (!strcmp(c, "AOUT")) {
    cmd_aout(host, argc, argv);
  } else if (!strcmp(c, "AIN")) {
    cmd_ain(host, argc, argv);
  } else if (!strcmp(c, "TLOG")) {
    cmd_tlog(host, argc, argv);
  } else if (!strcmp(c, "TRST")) {
    cmd_trst(host, argc, argv);
  } else if (!strcmp(c, "I2CS")) {
    cmd_i2cs(host, argc, argv);
  } else if (!strcmp(c, "I2CSET")) {
    cmd_i2cset(host, argc, argv);
  } else if (!strcmp(c, "I2CGET")) {
    cmd_i2cget(host, argc, argv);
  } else if (!strcmp(c, "SER")) {
    cmd_ser(host, argc, argv);
  } else if (!strcmp(c, "SERW")) {
    cmd_serw(host, argc, argv);
  } else if (!strcmp(c, "SERR")) {
    cmd_serr(host);
  } else if (!strcmp(c, "SERERR")) {           // SERERR: OK <parity errors> <framing errors> since the last SERERR
    ser_take_events();
    host->printf("OK %u %u\n", (unsigned)ser_parity_err, (unsigned)ser_frame_err);
    ser_parity_err = ser_frame_err = 0;
  } else if (!strcmp(c, "CAP")) {
    cmd_cap(host, argc, argv);
  } else if (!strcmp(c, "CAPR")) {
    cmd_capr(host, argc, argv);
  } else if (!strcmp(c, "I2CREAD")) {        // I2CREAD <reg>: reads return the registers from here
    i2c_read_base = argc > 1 ? strtoul(argv[1], NULL, 0) : 0;
    host->printf("OK\n");
  } else if (!strcmp(c, "MFREE")) {
    cmd_mfree(host);
  } else if (!strcmp(c, "I2CSTAT")) {
    // OK <writes> <reads> <bytes in> <length of the last write> <pointer>
    host->printf("OK %u %u %u %u %u\n", (unsigned)i2c_writes, (unsigned)i2c_reads, (unsigned)i2c_bytes_in,
                 (unsigned)i2c_last_len, (unsigned)i2c_ptr);
  } else {
    return false;
  }
  return true;
}
