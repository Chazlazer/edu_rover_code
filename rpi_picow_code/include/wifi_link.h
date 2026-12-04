#ifndef WIFI_LINK_H
#define WIFI_LINK_H

#include <Arduino.h>
#include "commands.h"

// Wi-Fi UDP link that replaces the NRF24 radio.
// The Pico W runs its own hotspot; ally_controller.py sends one 14-byte
// Commands packet per UDP datagram (50 Hz).

// Start the hotspot and open the UDP port. Returns false on failure.
bool wifi_link_init();

// Read any waiting packets into cmd (newest wins). If no valid packet has
// arrived for LINK_TIMEOUT_MS, cmd is reset to neutral (failsafe).
void wifi_link_update(Commands &cmd);

// True if a valid packet arrived within the last LINK_TIMEOUT_MS.
bool wifi_link_connected();

// True if at least one device (e.g. the Ally) is joined to the hotspot.
// Updated by wifi_link_update() (core 0).
bool wifi_link_client_joined();

// How many different address:port pairs sent controller packets in the last
// second. Should be 1; 2+ means more than one controller script is running
// and their inputs are being mixed together.
int wifi_link_sender_count();
String wifi_link_senders();   // e.g. "192.168.8.12:50123, 192.168.8.12:50124"

#endif
