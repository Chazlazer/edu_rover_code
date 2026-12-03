#ifndef SOFTWARE_DEF_H
#define SOFTWARE_DEF_H

#define SPIN_MODE 1
#define CAR_MODE 2
#define SLIDE_MODE 3
#define DCAR_MODE 4
#define PEN_MODE 5

// Wi-Fi link (ROBOT_IP / ROBOT_PORT in ally_controller.py must match)
#define WIFI_AP_SSID    "EduRover"
#define WIFI_AP_PASS    "edurover"      // WPA2: at least 8 characters
#define WIFI_AP_IP      192, 168, 8, 1  // same address as the Mip, so the script needs no changes
#define WIFI_AP_CHANNEL 1               // 2.4 GHz channel: use 1, 6 or 11 (least crowded one)
#define UDP_PORT        5005
#define LINK_TIMEOUT_MS 500             // go neutral if no packet for this long

// Telemetry (tools/rover_telemetry.py)
#define TELEMETRY_PORT        5006
#define TELEMETRY_INTERVAL_MS 50        // 20 updates per second
#define TELEMETRY_TIMEOUT_MS  3000      // stop streaming if the viewer goes quiet

// Driving feel (racing-game controls, see drive_input.h)
// Speeds are fractions of full speed; rates are "full speed per second"
#define MAX_STEER_DEG    17.5f  // steering angle at full stick
#define STICK_DEADZONE   0.08f  // ignore stick movement within 8% of centre
#define TRIGGER_DEADZONE 0.03f  // ignore the first 3% of trigger pull
#define TRIGGER_FULL     0.92f  // full speed is reached at 92% of trigger travel
#define THROTTLE_EXPO    0.2f   // 0 = linear, 1 = very soft near zero
#define REVERSE_MAX      0.75f  // reverse top speed (75% of forward)
#define ACCEL_RATE       5.0f   // 0 -> full speed in 0.2 s
#define BRAKE_RATE       4.0f   // full brake: full speed -> stop in 0.25 s
#define COAST_RATE       1.5f   // trigger released: slows to a stop in ~0.7 s
#define STOPPED_SPEED    0.02f  // below this the rover counts as stopped

// Motor Polarity
#define M1_POL -1.0
#define M2_POL 1.0
#define M3_POL 1.0
#define M4_POL -1.0

// Servo Offsets
#define SERVO1_OFFSET 126.00
#define SERVO2_OFFSET 12.00
#define SERVO3_OFFSET 23.03
#define SERVO4_OFFSET 131.02

#endif