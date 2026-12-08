// BLE beacon and scanner (firmware 0.40), for testing a target's BLE: the C3 advertises a known name for the target to
// find, or scans for the target's advertisements. It uses the C3's own radio: on a board whose chip antenna is
// missing only a few centimetres are reached, which is still enough next to the target.
//
//   BLE                         the C3's BLE address: OK <mac>
//   BLEADV <name> [<ms>]        advertise <name> (up to 18 characters: what fits next to the other fields;
//                               non-connectable, undirected) every <ms> (20 .. 10240, default 100);
//                               the manufacturer data (company 0xFFFF, test use) carries a 32-bit counter that
//                               the C3 raises once a second: OK <mac>
//   BLEADV 0                    stop advertising
//   BLESCAN <ms> [active|passive] [<filter>]   scan for <ms> (100 .. 60000, rounded up to whole seconds; the
//                               command answers when the scan is over), every report counted:
//                               OK <devices> <reports> <filter reports> <filter rssi mean> <min> <max>
//                               | <mac> <rssi> <name>; ... (up to 8 devices, strongest first). The filter matches a
//                               device name containing it or a MAC address (aa:bb:..) equal to it.
#pragma once

#include <Arduino.h>

bool ble_command(Stream *host, int argc, char **argv);
void ble_loop();
