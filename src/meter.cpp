#include "meter.h"

#include <Arduino.h>
#include <stdlib.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_cpu.h"
#include "freertos/FreeRTOS.h"
#include "soc/gpio_reg.h"
#include "config.h"
#include "tuart.h"

static uint32_t claimed = 0;
static bool tlog = false;
static int aout_pin = -1;

// pins the meter may use: the power pins (target on its own supply), the reset wire (then no reset any more until
// the C3 restarts) and the JTAG TMS / sniff line B wire
static bool pin_ok(int pin) {
  return pin == PIN_BOOT || pin == 1 || pin == 3 || pin == 7 || pin == 10 || pin == PIN_RST || pin == PIN_SNIFF_B;
}

static const uint8_t power_pins[] = PWR_PINS;

// Only the first use resets a pin: later commands keep its state (an output level, a pull), so that the line does
// not float for a moment between two commands.
static void release(int pin) {
  if (claimed & (1u << pin)) return;
  claimed |= 1u << pin;
  gpio_reset_pin((gpio_num_t)pin);          // GPIO function, input, no pull
  pinMode(pin, INPUT);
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
      host->printf("ERR pin %d: use %d, 1, 3, %d, 7, 10 or %d\n", pin, PIN_BOOT, PIN_RST, PIN_SNIFF_B);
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

// ---------------------------------------------------------------- digital

static void cmd_dout(Stream *host, int argc, char **argv) {
  int pin = argc > 1 ? atoi(argv[1]) : -1;
  if (argc != 3 || !pin_ok(pin)) {
    host->printf("ERR DOUT <pin> 0|1|z|u|d\n");
    return;
  }
  claim(pin);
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

static const ledc_timer_t AOUT_TIMER = LEDC_TIMER_0;
static const ledc_channel_t AOUT_CH = LEDC_CHANNEL_0;
static const uint32_t AOUT_HZ = 78125;      // 80 MHz / 1024: 10 bits

static void cmd_aout(Stream *host, int argc, char **argv) {
  int pin = argc > 1 ? atoi(argv[1]) : -1;
  if (argc != 3 || !pin_ok(pin)) {
    host->printf("ERR AOUT <pin> <duty 0..1023>|z\n");
    return;
  }
  if (argv[2][0] == 'z') {
    if (aout_pin >= 0) ledc_stop(LEDC_LOW_SPEED_MODE, AOUT_CH, 0);
    if (aout_pin >= 0) pinMode(aout_pin, INPUT);
    aout_pin = -1;
    claim(pin);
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
    if (aout_pin >= 0) {
      ledc_stop(LEDC_LOW_SPEED_MODE, AOUT_CH, 0);
      pinMode(aout_pin, INPUT);
    }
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

void meter_tlog_end() {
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
    if (!baud) {
      host->printf("OK\n");
      return;
    }
    if (baud < 1200 || baud > 5000000) {
      host->printf("ERR baud 1200..5000000\n");
      return;
    }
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
    host->printf("ERR the reset or BOOT wire is a meter pin now (restart the C3 to get it back)\n");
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
  } else {
    return false;
  }
  return true;
}
