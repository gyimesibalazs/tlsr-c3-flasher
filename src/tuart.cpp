#include "tuart.h"

#include <Arduino.h>
#include <stdarg.h>
#include "driver/gpio.h"
#include "driver/uart.h"
#include "config.h"
#include "uartlog.h"

static const uart_port_t TUART = UART_NUM_1;
static bool on = false;
static uint32_t cur_baud = 0;
static int cur_rx_buf = 0, cur_tx_buf = 0;     // the session's driver buffers
static bool tx_use = true;                     // false: the TX wire has another owner, the UART only receives
// received bytes taken out of a driver that was restarted in a running session (tuart_tx_use), not read yet
static uint8_t *carry = NULL;
static size_t carry_n = 0, carry_pos = 0;

static int tx_pin() { return tx_use ? PIN_BRIDGE_TX : UART_PIN_NO_CHANGE; }

// Installs the driver for the session's speed and buffers and connects the pins; TX only while this file has it
static bool driver_start() {
  uart_config_t cfg = {};
  cfg.baud_rate = (int)cur_baud;
  cfg.data_bits = UART_DATA_8_BITS;
  cfg.parity = UART_PARITY_DISABLE;
  cfg.stop_bits = UART_STOP_BITS_1;
  cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
  cfg.source_clk = UART_SCLK_DEFAULT;
  if (uart_driver_install(TUART, cur_rx_buf, cur_tx_buf, 0, NULL, 0) != ESP_OK) {
    ulog_event("UART driver install failed");
    return false;
  }
  uart_param_config(TUART, &cfg);
  uart_set_pin(TUART, tx_pin(), PIN_SWS_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
  uart_set_rx_timeout(TUART, 2);               // hand received bytes over after 2 idle character times
  uart_set_rx_full_threshold(TUART, 64);       // more time for the interrupt at 921600 (a byte every 11 µs)
  gpio_pullup_en((gpio_num_t)PIN_SWS_RX);
  uart_flush_input(TUART);
  return true;
}

static void carry_drop() {
  free(carry);
  carry = NULL;
  carry_n = carry_pos = 0;
}

bool tuart_begin(uint32_t baud, int rx_buf, int tx_buf, const char *session) {
  tuart_end();
  ulog_start("%s, %u baud", session, (unsigned)baud);
  cur_baud = baud;
  cur_rx_buf = rx_buf;
  cur_tx_buf = tx_buf;
  pinMode(PIN_SWS_TX, INPUT);                  // the resistor side of the SWS wire stays quiet
  if (!driver_start()) return false;
  on = true;
  return true;
}

void tuart_end() {
  if (!on) return;
  on = false;
  carry_drop();
  ulog_event("end");
  ulog_flush();
  if (uart_is_driver_installed(TUART)) uart_driver_delete(TUART);
  if (tx_use) pinMode(PIN_BRIDGE_TX, INPUT);
}

// Giving the TX pin away in a running session restarts the driver without it. The driver keeps the TX pin it was
// given until another one is named or it is deleted, and switches that pin's output off then: left as it is, the
// end of the session would switch off what the new owner drives on the pin. A driver installed anew without a TX
// pin has none to switch off. The session and its log go on; received bytes nobody has read yet are kept and come
// first from tuart_read, bytes arriving during the restart are lost.
void tuart_tx_use(bool use) {
  if (tx_use == use) return;
  tx_use = use;
  if (!on) return;
  if (use) {
    uart_set_pin(TUART, PIN_BRIDGE_TX, PIN_SWS_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    return;
  }
  size_t n = 0;
  uart_get_buffered_data_len(TUART, &n);
  if (n > 0 && !carry) {
    carry = (uint8_t *)malloc(n);
    if (carry) {
      int got = uart_read_bytes(TUART, carry, (uint32_t)n, 0);
      carry_n = got > 0 ? (size_t)got : 0;
      carry_pos = 0;
      if (!carry_n) carry_drop();
    } else {
      ulog_event("%u received bytes lost: no memory to keep them", (unsigned)n);
    }
  }
  uart_driver_delete(TUART);
  ulog_event("UART restarted without TX: the pin has another owner");
  if (!driver_start()) {
    on = false;
    carry_drop();
    ulog_event("end");
    ulog_flush();
  }
}

bool tuart_on() { return on; }
uint32_t tuart_baud() { return cur_baud; }

void tuart_write(const uint8_t *d, int n) {
  if (n <= 0) return;
  ulog_tx(d, n);
  uart_write_bytes(TUART, (const char *)d, n);
}

bool tuart_wait_tx(uint32_t ms) { return uart_wait_tx_done(TUART, pdMS_TO_TICKS(ms)) == ESP_OK; }

size_t tuart_available() {
  size_t n = 0;
  uart_get_buffered_data_len(TUART, &n);
  return n + (carry_n - carry_pos);
}

int tuart_read(uint8_t *d, int max, uint32_t timeout_ms) {
  if (max <= 0) return 0;
  int got = 0;
  if (carry) {                                 // what an earlier driver had received comes first, without waiting
    got = (int)min((size_t)max, carry_n - carry_pos);
    memcpy(d, carry + carry_pos, got);
    carry_pos += got;
    if (carry_pos >= carry_n) carry_drop();
    timeout_ms = 0;
  }
  if (got < max) {
    int more = uart_read_bytes(TUART, d + got, (uint32_t)(max - got), pdMS_TO_TICKS(timeout_ms));
    if (more > 0) got += more;
  }
  if (got <= 0) return 0;
  ulog_rx(d, got);
  return got;
}

void tuart_flush_input() {
  uint8_t b[128];
  size_t n = tuart_available();
  bool any = n > 0;
  if (any) ulog_event("dropped as stale:");
  while (n > 0) {
    int got = tuart_read(b, n < sizeof(b) ? (int)n : (int)sizeof(b), 0);
    if (got <= 0) break;
    n -= got;
  }
  carry_drop();
  uart_flush_input(TUART);
}

void tuart_set_baud(uint32_t baud) {
  ulog_event("baud %u", (unsigned)baud);
  uart_set_baudrate(TUART, baud);
  cur_baud = baud;
}

void tuart_release_tx() {
  if (tx_use) pinMode(PIN_BRIDGE_TX, INPUT);
}

void tuart_attach_tx() {
  if (tx_use) uart_set_pin(TUART, PIN_BRIDGE_TX, PIN_SWS_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
}

void tuart_event(const char *fmt, ...) {
  char text[160];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(text, sizeof(text), fmt, ap);
  va_end(ap);
  ulog_event("%s", text);
}
