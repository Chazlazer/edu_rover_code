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

// Core split: core 1 runs drive control at a fixed rate; core 0 runs Wi-Fi,
// telemetry, battery, LED and serial debug.
#define CONTROL_PERIOD_US      4000   // 250 Hz control loop (about what it ran at before)
#define DEBUG_PRINT_INTERVAL_MS 100   // serial debug line 10x per second (was every loop)

// Telemetry (tools/rover_telemetry.py)
#define TELEMETRY_PORT        5006
#define TELEMETRY_INTERVAL_MS 50        // 20 updates per second
#define TELEMETRY_TIMEOUT_MS  3000      // stop streaming if the viewer goes quiet

// Battery (2S LiPo, see battery.h)
#define BATTERY_CELLS        2
#define BATTERY_LOW_V        7.0f   // 3.5 V/cell: time to stop and charge
#define BATTERY_SAMPLES      16     // ADC readings averaged per update
#define BATTERY_FILTER_S     2.0f   // smoothing time constant, seconds
#define BATTERY_CALIBRATION  1.0f   // = multimeter voltage / reported voltage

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

// Steering servos (see steering.h)
// Allowed angle per wheel in degrees: 0 = straight, + = turned toward the left.
// Used to pick which way a wheel faces (e.g. -90 vs +90 in side mode); the
// pulse is also always kept inside that wheel's MIN_US..MAX_US below.
#define WHEEL_LF_MIN_DEG  -96.0f
#define WHEEL_LF_MAX_DEG   14.0f
#define WHEEL_RF_MIN_DEG  -23.0f
#define WHEEL_RF_MAX_DEG  114.0f
#define WHEEL_LB_MIN_DEG  -12.0f
#define WHEEL_LB_MAX_DEG  125.0f
#define WHEEL_RB_MIN_DEG  -91.0f
#define WHEEL_RB_MAX_DEG   19.0f
#define SERVO_TEST_MIN_US 500   // raw-pulse test range in the calibration menu
#define SERVO_TEST_MAX_US 2500

// Standby ("park") pose: wheels turned to an X, +/- this angle
#define STANDBY_ANGLE_DEG 68.75f

// Servo calibration, per wheel (set these with the serial calibration menu:
// type "cal" in the serial monitor, then "save" prints this block).
//   MIN/MAX_US  pulse range the servo is never driven outside of
//   TRIM_US     pulse with the wheel exactly straight (Ackerman + double Ackerman)
//   SIDE_US     pulse with the wheel exactly sideways (side mode)
//   SPIN_US     pulse at the spin-in-place angle (spin mode)
//   PARK_US     pulse at the standby X pose
//   US_PER_DEG  how far the pulse moves per degree of steering around each
//               pose (negative if the servo turns the other way)
// LF and RB sit at -90 (turned right) in side mode, RF and LB at +90.
// These defaults reproduce the previous offset table exactly.
#define WHEEL_LF_MIN_US     900
#define WHEEL_LF_MAX_US     2200
#define WHEEL_LF_TRIM_US    2029
#define WHEEL_LF_SIDE_US    1040
#define WHEEL_LF_SPIN_US    1389
#define WHEEL_LF_PARK_US    1226
#define WHEEL_LF_US_PER_DEG 11.667f

#define WHEEL_RF_MIN_US     900
#define WHEEL_RF_MAX_US     2200
#define WHEEL_RF_TRIM_US    1118
#define WHEEL_RF_SIDE_US    2150
#define WHEEL_RF_SPIN_US    1635
#define WHEEL_RF_PARK_US    1767
#define WHEEL_RF_US_PER_DEG 9.444f

#define WHEEL_LB_MIN_US     900
#define WHEEL_LB_MAX_US     2200
#define WHEEL_LB_TRIM_US    1013
#define WHEEL_LB_SIDE_US    1985
#define WHEEL_LB_SPIN_US    1531
#define WHEEL_LB_PARK_US    1663
#define WHEEL_LB_US_PER_DEG 9.444f

#define WHEEL_RB_MIN_US     900
#define WHEEL_RB_MAX_US     2200
#define WHEEL_RB_TRIM_US    1970
#define WHEEL_RB_SIDE_US    1000
#define WHEEL_RB_SPIN_US    1331
#define WHEEL_RB_PARK_US    1168
#define WHEEL_RB_US_PER_DEG 11.667f

// Staggered servo moves: when any wheel has to turn more than SERVO_BIG_MOVE_DEG
// (e.g. switching mode), group 0 moves first and each later group waits
// SERVO_STAGGER_MS more. Default: one front and one back servo first (LF + RB),
// then the other two. Drive motors are held until SERVO_SETTLE_MS after the
// last group starts.
#define SERVO_STAGGER_MS    100
#define SERVO_BIG_MOVE_DEG  50.0f   // above normal steering swings (max ~44 deg), below mode changes (55-90 deg)
#define SERVO_SETTLE_MS     300
#define WHEEL_LF_GROUP 0
#define WHEEL_RF_GROUP 1
#define WHEEL_LB_GROUP 1
#define WHEEL_RB_GROUP 0

// Wheel speed control (wheel_control.h). Tune with the serial "pid" menu;
// its "save" stores the gains in flash, which then override these.
#define WHEEL_KP          7.0f    // PWM per rad/s of speed error
#define WHEEL_KI          10.0f
#define WHEEL_KD          0.001f
#define WHEEL_KV          0.0f    // feedforward PWM per rad/s (measure with "sweep")
#define WHEEL_KS          0.0f    // feedforward PWM to overcome friction
#define WHEEL_I_LIMIT     255.0f  // PID part limited to +/- this
#define WHEEL_OUTPUT_RAMP 10000.0f // max PWM change per second
#define WHEEL_STOP_VEL    0.3f    // target 0 and slower than this: motor off, PID reset

// IMU (imu.h)
#define IMU_MAHONY_KP   1.0f    // how fast roll/pitch are pulled toward gravity
#define IMU_BIAS_TRACK  0.002f  // gyro bias update rate while standing still (per sample)
#define TIP_ANGLE_DEG   60.0f   // roll or pitch past this -> motors cut (tipped over)
#define TIP_RESET_DEG   30.0f   // ...until back within this
#define TIP_TIME_MS     300     // must be tipped this long to count

// Odometry (odometry.h)
#define ODOM_DROPOUT_PWM 80.0f  // wheel with more PWM than this but reading ~0 is ignored (encoder dropout)

// Motor Polarity
#define M1_POL -1.0
#define M2_POL 1.0
#define M3_POL 1.0
#define M4_POL -1.0

#endif