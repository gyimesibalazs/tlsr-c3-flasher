// Runs src/tuart.cpp natively on a model of the ESP-IDF UART driver's pin bookkeeping, for tests/test_uartlog.py:
//   tuart_sim <export.bin>
// The model: the driver remembers the TX pin it was given. Setting the pins lets go of the old TX pin only when a
// new one is named; deleting the driver switches off the output of the TX pin it still remembers.
// The session: a target log with received bytes waiting, the TX pin handed to another owner who drives it, more
// bytes, the end. Prints key=value results and writes the UART log's export.
#include <cstdio>
#include <cstring>
#include <deque>
#include <vector>
#include "Arduino.h"
#include "driver/uart.h"
#include "../../src/config.h"
#include "../../src/tuart.h"
#include "../../src/uartlog.h"

static uint32_t clock_us = 1000;
uint32_t ulog_test_now_us() { return clock_us; }
uint32_t ulog_test_heap_largest() { return 1u << 30; }
uint32_t millis() { return clock_us / 1000; }
uint32_t micros() { return clock_us; }
void delay(uint32_t ms) { clock_us += ms * 1000; }

static bool out_on[32];                          // the pin's output driver is enabled
void pinMode(int pin, int mode) { out_on[pin] = mode == OUTPUT; }

static bool installed = false;
static int drv_tx = -1, installs = 0;
static std::deque<uint8_t> rx;                   // the driver's receive buffer

esp_err_t uart_driver_install(uart_port_t, int, int, int, void *, int) {
  if (installed) return -1;
  installed = true;
  installs++;
  drv_tx = -1;
  rx.clear();
  return ESP_OK;
}
esp_err_t uart_driver_delete(uart_port_t) {
  if (drv_tx >= 0) out_on[drv_tx] = false;
  drv_tx = -1;
  installed = false;
  rx.clear();
  return ESP_OK;
}
bool uart_is_driver_installed(uart_port_t) { return installed; }
esp_err_t uart_param_config(uart_port_t, const uart_config_t *) { return ESP_OK; }
esp_err_t uart_set_pin(uart_port_t, int tx, int, int, int) {
  if (tx < 0) return ESP_OK;
  if (drv_tx >= 0) out_on[drv_tx] = false;
  drv_tx = tx;
  out_on[tx] = true;
  return ESP_OK;
}
esp_err_t uart_set_baudrate(uart_port_t, uint32_t) { return ESP_OK; }
esp_err_t uart_set_rx_timeout(uart_port_t, uint8_t) { return ESP_OK; }
esp_err_t uart_set_rx_full_threshold(uart_port_t, int) { return ESP_OK; }
int uart_write_bytes(uart_port_t, const void *, size_t n) { return (int)n; }
esp_err_t uart_wait_tx_done(uart_port_t, uint32_t) { return ESP_OK; }
esp_err_t uart_get_buffered_data_len(uart_port_t, size_t *n) {
  *n = rx.size();
  return ESP_OK;
}
esp_err_t uart_flush_input(uart_port_t) {
  rx.clear();
  return ESP_OK;
}
int uart_read_bytes(uart_port_t, void *buf, uint32_t n, uint32_t) {
  uint32_t k = 0;
  for (; k < n && !rx.empty(); k++) {
    ((uint8_t *)buf)[k] = rx.front();
    rx.pop_front();
  }
  return (int)k;
}

static void target_sends(const char *text) {
  if (!installed) return;
  for (const char *c = text; *c; c++) rx.push_back((uint8_t)*c);
  clock_us += 5000;
}

int main(int argc, char **argv) {
  if (argc < 2) return 2;
  bool began = tuart_begin(115200, 16384, 256, "target log");
  bool tx_attached = out_on[PIN_BRIDGE_TX];
  target_sends("before ");
  tuart_tx_use(false);                           // the hand-over, then the new owner drives the pin
  bool on_after = tuart_on();
  pinMode(PIN_BRIDGE_TX, OUTPUT);
  target_sends("after");
  size_t avail = tuart_available();
  uint8_t got[64];
  int n = tuart_read(got, sizeof(got), 0);
  clock_us += 5000;
  tuart_attach_tx();                             // must leave the pin alone as well
  tuart_release_tx();
  bool kept_running = out_on[PIN_BRIDGE_TX];
  tuart_end();
  printf("began=%d tx_attached=%d on_after=%d installs=%d avail=%u read=%.*s kept_running=%d kept_end=%d\n", began,
         tx_attached, on_after, installs, (unsigned)avail, n, (const char *)got, kept_running, out_on[PIN_BRIDGE_TX]);
  // taken back: the next session has its TX again and makes the pin an input when it ends
  tuart_tx_use(true);
  tuart_begin(115200, 256, 256, "next");
  bool tx_again = out_on[PIN_BRIDGE_TX];
  tuart_end();
  printf("tx_again=%d released=%d\n", tx_again, !out_on[PIN_BRIDGE_TX]);
  // the log of the session with the hand-over
  tuart_tx_use(true);
  tuart_begin(115200, 16384, 256, "target log");
  target_sends("before ");
  tuart_tx_use(false);
  target_sends("after");
  n = tuart_read(got, sizeof(got), 0);
  tuart_end();
  tuart_tx_use(true);
  FILE *o = fopen(argv[1], "wb");
  uint32_t len = ulog_export_len();
  std::vector<uint8_t> x(len);
  ulog_export(0, x.data(), (int)len);
  fwrite(x.data(), 1, len, o);
  fclose(o);
  return 0;
}
