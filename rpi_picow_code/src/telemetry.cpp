#include <WiFi.h>
#include <WiFiUdp.h>

#include "telemetry.h"
#include "software_configs.h"

static WiFiUDP tel_udp;
static IPAddress sub_ip;
static uint16_t sub_port = 0;
static uint32_t last_sub_ms = 0;
static uint32_t last_send_ms = 0;

// Column names, sent as the header line. Must match the order in send_data().
static const char HEADER[] =
    "#t_ms,mode,speed_cmd,steer_cmd,link,loop_us,bat_v,bat_pct,"
    "LF_target,LF_vel,LF_pwm,LF_steer,"
    "RF_target,RF_vel,RF_pwm,RF_steer,"
    "LB_target,LB_vel,LB_pwm,LB_steer,"
    "RB_target,RB_vel,RB_pwm,RB_steer,"
    "x,y,yaw,vx,vy,wz,imu,roll,pitch,tipped";

void telemetry_init(){
    tel_udp.begin(TELEMETRY_PORT);
}

static void send_line(const char *line, int len){
    tel_udp.beginPacket(sub_ip, sub_port);
    tel_udp.write((const uint8_t*)line, len);
    tel_udp.endPacket();
}

static void send_data(const TelemetryData &d){
    char buf[512];
    int n = snprintf(buf, sizeof(buf), "%lu,%d,%.3f,%.2f,%d,%lu,%.2f,%.0f",
                     (unsigned long)d.t_ms, d.mode, d.speed_cmd, d.steer_cmd,
                     d.link ? 1 : 0, (unsigned long)d.loop_us, d.bat_v, d.bat_pct);
    for(int i = 0; i < 4 && n < (int)sizeof(buf); i++){
        const WheelTelemetry &w = d.wheel[i];
        n += snprintf(buf + n, sizeof(buf) - n, ",%.2f,%.2f,%.1f,%.2f",
                      w.vel_target, w.vel_measured, w.pwm, w.steer_deg);
    }
    if(n < (int)sizeof(buf)){
        n += snprintf(buf + n, sizeof(buf) - n, ",%.3f,%.3f,%.4f,%.3f,%.3f,%.3f,%d,%.4f,%.4f,%d",
                      d.x, d.y, d.yaw, d.vx, d.vy, d.wz, d.imu, d.roll, d.pitch, d.tipped ? 1 : 0);
    }
    if(n >= (int)sizeof(buf)) n = sizeof(buf) - 1;
    send_line(buf, n);
}

void telemetry_update(const TelemetryData &d){
    // Any packet on the telemetry port (re)subscribes the sender
    while(tel_udp.parsePacket() > 0){
        sub_ip = tel_udp.remoteIP();
        sub_port = tel_udp.remotePort();
        last_sub_ms = millis();
        send_line(HEADER, sizeof(HEADER) - 1);
    }

    bool subscribed = sub_port != 0 && (millis() - last_sub_ms) < TELEMETRY_TIMEOUT_MS;
    if(subscribed && (millis() - last_send_ms) >= TELEMETRY_INTERVAL_MS){
        last_send_ms = millis();
        send_data(d);
    }
}
