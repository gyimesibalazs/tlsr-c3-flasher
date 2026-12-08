#include "blelink.h"

#include "meter.h"
#include "uartlog.h"

#include <BLEAdvertisedDevice.h>
#include <BLEDevice.h>
#include <BLEScan.h>
#include <esp_log.h>
#include <string.h>

#include <algorithm>
#include <vector>

static bool ble_up = false;
static bool advertising = false;
static String adv_name;
static uint32_t adv_counter = 0;
static uint32_t adv_last_ms = 0;
// what fits into the 31 bytes of an advertisement next to the flags (3) and the manufacturer data (8); a field
// that does not fit would be left out without notice
static const size_t ADV_NAME_MAX = 18;
// a blocking scan: a length of 0 would mean "until stopped" to the stack and never return
static const uint32_t SCAN_MIN_MS = 100, SCAN_MAX_MS = 60000;

// the BLE stack needs about 70 kB of heap: the UART log's store gives its room back first (the log is lost) and is
// sized with a larger reserve from then on
static bool ble_init() {
  if (ble_up) return true;
  ulog_release();
  meter_release_buffers();
  ulog_reserve_user(ULOG_USER_BLE, true);
  esp_log_level_set("*", ESP_LOG_NONE);  // the stack's own messages would land between the host protocol's lines
  BLEDevice::init("c3-flasher");
  ble_up = BLEDevice::getInitialized();
  return ble_up;
}

// the advertisement: flags, the name, and manufacturer data 0xFFFF + a 32-bit counter (little endian)
static void adv_load() {
  BLEAdvertisementData d;
  d.setFlags(0x06);  // LE general discoverable, BR/EDR not supported
  d.setName(adv_name);
  char m[6] = {(char)0xFF, (char)0xFF, (char)(adv_counter & 0xFF), (char)((adv_counter >> 8) & 0xFF),
               (char)((adv_counter >> 16) & 0xFF), (char)((adv_counter >> 24) & 0xFF)};
  d.setManufacturerData(String(m, sizeof(m)));
  BLEDevice::getAdvertising()->setAdvertisementData(d);
}

void ble_loop() {
  if (!advertising || millis() - adv_last_ms < 1000) return;
  adv_last_ms = millis();
  adv_counter++;
  adv_load();  // the stack takes new data while advertising
}

struct Seen {
  String mac;
  String name;
  int rssi;
};

class ScanCounter : public BLEAdvertisedDeviceCallbacks {
 public:
  String filter;
  uint32_t reports = 0, hits = 0;
  int32_t rssi_sum = 0;
  int rssi_min = 0, rssi_max = -200;
  std::vector<Seen> seen;

  void onResult(BLEAdvertisedDevice dev) override {
    reports++;
    String mac = dev.getAddress().toString().c_str();
    String name = dev.haveName() ? String(dev.getName().c_str()) : String("-");
    int rssi = dev.getRSSI();
    auto it = std::find_if(seen.begin(), seen.end(), [&](const Seen &s) { return s.mac == mac; });
    if (it == seen.end()) {
      if (seen.size() < 64) seen.push_back({mac, name, rssi});
    } else {
      it->rssi = std::max(it->rssi, rssi);
      if (it->name == "-") it->name = name;
    }
    if (filter.length() && (mac.equalsIgnoreCase(filter) || name.indexOf(filter) >= 0)) {
      hits++;
      rssi_sum += rssi;
      rssi_min = hits == 1 ? rssi : std::min(rssi_min, rssi);
      rssi_max = std::max(rssi_max, rssi);
    }
  }
};

bool ble_command(Stream *host, int argc, char **argv) {
  const char *c = argv[0];
  if (!strcmp(c, "BLEADV") && argc >= 2 && !strcmp(argv[1], "0") && !ble_up) {
    host->printf("OK\n");  // nothing advertises: no need to start the stack (it keeps ~70 kB of heap)
    return true;
  }
  if ((!strcmp(c, "BLE") || !strcmp(c, "BLEADV") || !strcmp(c, "BLESCAN")) && argc >= 1 && !ble_init()) {
    host->printf("ERR the BLE stack did not start (heap %u)\n", (unsigned)esp_get_free_heap_size());
    return true;
  }
  if (!strcmp(c, "BLE")) {
    host->printf("OK %s heap=%u\n", BLEDevice::getAddress().toString().c_str(), (unsigned)esp_get_free_heap_size());
  } else if (!strcmp(c, "BLEADV")) {
    if (argc < 2) {
      host->printf("ERR BLEADV <name> [<ms>] | BLEADV 0\n");
      return true;
    }
    BLEAdvertising *adv = BLEDevice::getAdvertising();
    if (!strcmp(argv[1], "0")) {
      adv->stop();
      advertising = false;
      host->printf("OK\n");
      return true;
    }
    uint32_t ms = argc > 2 ? strtoul(argv[2], NULL, 0) : 100;
    if (ms < 20 || ms > 10240) {
      host->printf("ERR interval 20..10240 ms\n");
      return true;
    }
    if (strlen(argv[1]) > ADV_NAME_MAX) {
      host->printf("ERR name: up to %u characters\n", (unsigned)ADV_NAME_MAX);
      return true;
    }
    adv->stop();
    adv_name = argv[1];
    adv_counter = 0;
    adv_last_ms = millis();
    adv_load();
    adv->setAdvertisementType(0);  // NimBLE conn_mode BLE_GAP_CONN_MODE_NON: not connectable
    uint16_t units = (uint16_t)(ms * 1000 / 625);  // 0.625 ms units
    adv->setMinInterval(units);
    adv->setMaxInterval(units);
    advertising = adv->start();
    if (advertising)
      host->printf("OK %s\n", BLEDevice::getAddress().toString().c_str());
    else
      host->printf("ERR advertising did not start\n");
  } else if (!strcmp(c, "BLESCAN")) {
    if (argc < 2) {
      host->printf("ERR BLESCAN <ms> [active|passive] [<filter>]\n");
      return true;
    }
    uint32_t ms = strtoul(argv[1], NULL, 0);
    if (ms < SCAN_MIN_MS || ms > SCAN_MAX_MS) {
      host->printf("ERR BLESCAN <ms %u..%u> [active|passive] [<filter>]\n", (unsigned)SCAN_MIN_MS,
                   (unsigned)SCAN_MAX_MS);
      return true;
    }
    bool active = argc > 2 && !strcmp(argv[2], "active");
    static ScanCounter counter;
    counter = ScanCounter();
    counter.filter = argc > 3 ? argv[3] : "";
    BLEScan *scan = BLEDevice::getScan();
    scan->setAdvertisedDeviceCallbacks(&counter, true);  // every report, duplicates too
    scan->setActiveScan(active);
    scan->setInterval(100);  // 0.625 ms units: 62.5 ms, window = interval (continuous)
    scan->setWindow(100);
    scan->start((ms + 999) / 1000, false);  // blocks; whole seconds
    scan->clearResults();
    std::sort(counter.seen.begin(), counter.seen.end(), [](const Seen &a, const Seen &b) { return a.rssi > b.rssi; });
    host->printf("OK %u %u %u %d %d %d |", (unsigned)counter.seen.size(), (unsigned)counter.reports,
                 (unsigned)counter.hits, counter.hits ? (int)(counter.rssi_sum / (int32_t)counter.hits) : 0,
                 counter.hits ? counter.rssi_min : 0, counter.hits ? counter.rssi_max : 0);
    for (size_t i = 0; i < counter.seen.size() && i < 8; i++)
      host->printf(" %s %d %s;", counter.seen[i].mac.c_str(), counter.seen[i].rssi, counter.seen[i].name.c_str());
    host->printf("\n");
  } else {
    return false;
  }
  return true;
}
