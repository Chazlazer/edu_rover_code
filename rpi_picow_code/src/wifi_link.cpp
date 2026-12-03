#include <WiFi.h>
#include <WiFiUdp.h>

#include "wifi_link.h"
#include "software_configs.h"

static WiFiUDP udp;
static uint32_t last_packet_ms = 0;
static bool have_packet = false;
static volatile bool client_joined = false;  // read by core 1 for the LED
static uint32_t last_client_check_ms = 0;

bool wifi_link_init(){
    IPAddress ip(WIFI_AP_IP);
    IPAddress subnet(255, 255, 255, 0);

    // Must be set before softAP() so the hotspot and DHCP server use this address
    WiFi.softAPConfig(ip, ip, subnet);
    if(!WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS, WIFI_AP_CHANNEL)){
        return false;
    }
    return udp.begin(UDP_PORT) == 1;
}

// Copy a raw packet into the struct field by field, so the result doesn't
// depend on struct layout and button bytes are always a valid bool.
static void unpack(const uint8_t *buf, Commands &cmd){
    cmd.BUTTON_A     = buf[0]  != 0;
    cmd.BUTTON_B     = buf[1]  != 0;
    cmd.BUTTON_X     = buf[2]  != 0;
    cmd.BUTTON_Y     = buf[3]  != 0;
    cmd.BUTTON_L     = buf[4]  != 0;
    cmd.BUTTON_R     = buf[5]  != 0;
    cmd.BUTTON_WL    = buf[6]  != 0;
    cmd.BUTTON_WR    = buf[7]  != 0;
    cmd.JOYSTICK_L_X = buf[8];
    cmd.JOYSTICK_L_Y = buf[9];
    cmd.JOYSTICK_R_X = buf[10];
    cmd.JOYSTICK_R_Y = buf[11];
    cmd.TRIGGER_L    = buf[12];
    cmd.TRIGGER_R    = buf[13];
}

void wifi_link_update(Commands &cmd){
    uint8_t buf[COMMANDS_PACKET_SIZE];

    // Drain everything that's queued so we always act on the newest packet.
    // Packets of the wrong size are skipped (parsePacket moves past them).
    int len;
    while((len = udp.parsePacket()) > 0){
        if(len == COMMANDS_PACKET_SIZE && udp.read(buf, COMMANDS_PACKET_SIZE) == COMMANDS_PACKET_SIZE){
            unpack(buf, cmd);
            last_packet_ms = millis();
            have_packet = true;
        }
    }

    // Failsafe: no packets recently -> neutral (no throttle, centred sticks)
    if(!wifi_link_connected()){
        cmd = Commands();
    }

    // Check who's joined the hotspot a few times a second (query is slow-ish)
    if(millis() - last_client_check_ms >= 250){
        last_client_check_ms = millis();
        client_joined = WiFi.softAPgetStationNum() > 0;
    }
}

bool wifi_link_client_joined(){
    return client_joined;
}

bool wifi_link_connected(){
    return have_packet && (millis() - last_packet_ms) < LINK_TIMEOUT_MS;
}
