#include <Arduino.h>

#include "pid.h"
#include "imu.h"
#include "i2c.h"
#include "lowpass_filter.h"
#include "nrf.h"
#include "wifi_link.h"
#include "steering.h"
#include "drive_input.h"
#include "telemetry.h"
#include "battery.h"
#include "shared_state.h"
#include "servo_tool.h"
#include "pid_tool.h"
#include "pid_test.h"
#include "console.h"
#include "wheel_control.h"
#include "odometry.h"
#include <WiFi.h>
#include "hardware_configs.h"
#include "software_configs.h"
#include "controller.h"
#include "Encoder.h"
#include "motors.h"

bool Encoder::init_pio_block = false;
Encoder encoder1 = Encoder(pio0, 0, ENCA_1, 533.655);
Encoder encoder2 = Encoder(pio0, 1, ENCA_2, 533.655);
Encoder encoder3 = Encoder(pio0, 2, ENCA_3, 533.655);
Encoder encoder4 = Encoder(pio0, 3, ENCA_4, 533.655);

LowPassFilter lpf_vel1{0.02};
LowPassFilter lpf_vel2{0.02};
LowPassFilter lpf_vel3{0.02};
LowPassFilter lpf_vel4{0.02};

// Wheel speed control (feedforward + PID), order LF, RF, LB, RB.
// Gains from the "pid" menu / flash / software_configs.h.
WheelSpeedController wheel_ctrl[4];

// Steering servos: per-wheel angle limits + staggered big moves (steering.h)
SteeringServos steering;

Motor motor_1(MOTOR_1);
Motor motor_2(MOTOR_2);
Motor motor_3(MOTOR_3);
Motor motor_4(MOTOR_4);

// ============================================================================
//  Core split
//    Core 0 (setup/loop):   Wi-Fi link, telemetry, battery, status LED, debug
//    Core 1 (setup1/loop1): drive control at a fixed CONTROL_PERIOD_US
//  The Wi-Fi stack's interrupts all land on core 0, so they can't delay the
//  control loop. The cores only share data through shared_state.h.
// ============================================================================

void update_encoders();

// NRF24 is no longer used: it's left unconfigured, so it stays powered down.
// Controller input now comes over Wi-Fi UDP (see wifi_link.h).

// ---- Core 0 state ----
Commands link_cmd;                          // filled by wifi_link_update()

// ---- Core 1 state ----
Controller controller;
int mode = 4;                               // start in standby
bool buttonL_last_state = false;
bool buttonR_last_state = false;
bool buttonX_last_state = false;
bool buttonY_last_state = false;

// ---- Start-up status from core 1, printed by core 0 ----
static volatile bool control_ready = false;
static volatile bool imu_ok = false;
static volatile bool motor_driver_ok = false;
static volatile uint32_t motor_errors = 0;   // failed motor writes since boot

// ============================================================================
//  Core 0
// ============================================================================
void setup(){
  // Load the servo calibration (flash, else software_configs.h) before
  // anything else: the control core waits for it before moving the servos
  servo_tool_init();
  pid_tool_init();     // wheel speed gains (same flash sector, after servo_tool_init)

  pinMode(LED_BUILTIN, OUTPUT);

  Serial.begin(115200);
  // Give the serial monitor up to 3 s to attach so startup messages aren't lost
  // (core 1 is already driving the servos/motors meanwhile)
  while(!Serial && millis() < 3000){}
  Serial.println("Setup: starting");

  // Start Wi-Fi hotspot + UDP listener for the controller
  Serial.println("Setup: starting Wi-Fi hotspot");
  if(wifi_link_init()){
    Serial.print("Setup: hotspot '" WIFI_AP_SSID "' up at ");
    Serial.print(WiFi.softAPIP());
    Serial.println(", UDP port " + String(UDP_PORT));
  }else{
    Serial.println("Setup: Wi-Fi link FAILED to start");
  }
  telemetry_init();

  battery_init();
  Serial.printf("Setup: battery %.2f V (%.0f%%)%s\n", battery_voltage(), battery_percent(),
                battery_low() ? "  LOW - charge soon!" : "");

  // Report how core 1's start-up went
  uint32_t t0 = millis();
  while(!control_ready && millis() - t0 < 3000){ delay(10); }
  if(!control_ready){
    Serial.println("Setup: control core did NOT finish starting!");
  }else{
    Serial.println(motor_driver_ok ? "Setup: motor driver (ATtiny, I2C addr " + String(MOTOR_ADDR) + ") OK"
                                   : "Setup: motor driver (ATtiny, I2C addr " + String(MOTOR_ADDR) + ") NOT RESPONDING - check its power/wiring");
    if(imu_ok){
      Serial.printf("Setup: IMU OK (WHO_AM_I 0x%02X) - keep the rover still ~1 s for gyro calibration\n", imu_who_am_i());
    }else{
      Serial.printf("Setup: IMU not found (WHO_AM_I 0x%02X) - check wiring (driving still works, no odometry heading)\n", imu_who_am_i());
    }
  }
  Serial.println(servo_tool_cal_from_flash() ? "Setup: servo calibration loaded from flash"
                                             : "Setup: servo calibration from software_configs.h (none saved in flash)");
  Serial.println("Setup: done  (type 'cal' for the servo calibration menu)");
}

// Status LED: off = nothing joined to the hotspot,
// blinking every 250 ms = a device (e.g. the Ally) is connected
static void update_led(){
  static uint32_t last_ms = 0;
  static bool led_on = false;
  if(millis() - last_ms < 250) return;
  last_ms = millis();
  led_on = wifi_link_client_joined() ? !led_on : false;
  digitalWrite(LED_BUILTIN, led_on);
}

static void print_debug(const TelemetryData &t){
  // Quiet while the servo menu is open, so its replies stay readable
  if(console_menu_open()) return;
  static uint32_t last_ms = 0;
  if(millis() - last_ms < DEBUG_PRINT_INTERVAL_MS) return;
  last_ms = millis();
  static const char *MODE_NAMES[] = {"SPIN", "ACKERMAN", "DBL_ACKERMAN", "SIDE", "STANDBY", "PENDULUM"};
  const char *mode_name = (t.mode >= 0 && t.mode <= 5) ? MODE_NAMES[t.mode] : "?";
  // Link, mode, commands, steering (LF RF LB RB, deg), battery, loop time, I2C errors
  Serial.printf("link %s (%d sender%s)  mode %-12s  speed %+.2f  steer %+5.1f  wheels %.1f %.1f %.1f %.1f  "
                "bat %.2f V (%.0f%%)  ctrl %lu us  motor I2C err %lu  |  "
                "pose %+.2f %+.2f m %+4.0f deg  imu %s r %+3.0f p %+3.0f%s\n",
                t.link ? "OK  " : "LOST", wifi_link_sender_count(), wifi_link_sender_count() == 1 ? "" : "s", mode_name, t.speed_cmd, t.steer_cmd,
                t.wheel[0].steer_deg, t.wheel[1].steer_deg,
                t.wheel[2].steer_deg, t.wheel[3].steer_deg,
                t.bat_v, t.bat_pct,
                (unsigned long)t.loop_us, (unsigned long)motor_errors,
                t.x, t.y, t.yaw * RAD_TO_DEG,
                t.imu == 2 ? "OK" : (t.imu == 1 ? "CAL" : "--"),
                t.roll * RAD_TO_DEG, t.pitch * RAD_TO_DEG,
                t.tipped ? "  TIPPED - motors off" : "");

  // More than one controller sending at once mixes their inputs together
  // (flickering sticks, one bumper press skipping several modes)
  static uint32_t last_warn_ms = 0;
  if(wifi_link_sender_count() > 1 && millis() - last_warn_ms > 2000){
    last_warn_ms = millis();
    Serial.println("WARNING: " + String(wifi_link_sender_count()) +
                   " controllers sending at once: " + wifi_link_senders() +
                   "  -> close the extra copy of ally_controller.py");
  }
}

void loop(){
  // Fills link_cmd from the newest UDP packet; resets it to neutral if the
  // link has been silent for LINK_TIMEOUT_MS
  wifi_link_update(link_cmd);
  battery_update();
  shared_put_input(link_cmd, wifi_link_connected(), battery_percent());
  console_update();      // typed serial commands -> "cal" / "pid" menus
  servo_tool_update();
  pid_tool_update();

  TelemetryData tel;
  if(shared_get_telemetry(tel)){
    tel.bat_v   = battery_voltage();
    tel.bat_pct = battery_percent();
    // Wireless telemetry (only sent while tools/rover_telemetry.py is subscribed)
    telemetry_update(tel);
    print_debug(tel);
  }

  update_led();
  delay(1);   // packets arrive at 50 Hz; no need to spin flat out
}

// ============================================================================
//  Core 1: drive control
// ============================================================================
void setup1(){
  // Set Encoders to Quadrature
  encoder1.quadrature = Quadrature::ON;
  encoder2.quadrature = Quadrature::ON;
  encoder3.quadrature = Quadrature::ON;
  encoder4.quadrature = Quadrature::ON;

  // Init Encoders
  encoder1.init();
  encoder2.init();
  encoder3.init();
  encoder4.init();

  // Set Servos
  steering.begin();

  // Init I2C BUS
  init_i2c_bus();

  motor_driver_ok = i2c_device_present(Wire, MOTOR_ADDR);

  // IMU (doesn't block if it's missing; gyro calibrates in the background)
  imu_ok = imu_init();

  // Wait for core 0 to hand over the servo calibration (it does that first
  // thing in setup), so the wheels go straight to the saved park pose
  CalMenuCmd menu;
  ServoCal cal[WHEEL_COUNT];
  uint32_t t0 = millis();
  while(!shared_get_servo(menu, cal) && millis() - t0 < 1000){ delay(1); }

  control_ready = true;
}

void loop1(){
  static uint32_t next_us = micros();
  uint32_t start_us = micros();

  // Inputs from core 0
  Commands data_in;
  bool link_ok;
  float bat_pct;
  shared_get_input(data_in, link_ok, bat_pct);
  controller.rover.bat_percent = bat_pct;

  // Calibration menu: servo calibration in use, and (while the menu is open)
  // the pose/steering to hold and any wheels held at a commanded pulse
  CalMenuCmd menu = {false, STANDBY, 0.0f, {0, 0, 0, 0}};
  ServoCal servo_cal[WHEEL_COUNT];
  if(shared_get_servo(menu, servo_cal)){
    for(int w = 0; w < WHEEL_COUNT; w++) steering_set_cal(w, servo_cal[w]);
  }
  // Leaving the menu: park the wheels rather than jumping back into a drive mode
  static bool menu_was_open = false;
  if(menu_was_open && !menu.active) mode = STANDBY;
  menu_was_open = menu.active;

  // PID menu: wheel speed gains (always), and while open the tests to run
  PidMenuCmd pid_menu = {false, 0, PID_TEST_IDLE, 0.0f};
  WheelGains gains;
  if(shared_get_pid(pid_menu, gains)){
    for(int w = 0; w < 4; w++) wheel_ctrl[w].set_gains(gains);
  }
  static bool pid_was_open = false;
  if(pid_was_open && !pid_menu.active) mode = STANDBY;
  pid_was_open = pid_menu.active;

  update_encoders();

  // Check Modes
  // Placeholder for checking if mpu is 90 deg
  if(data_in.BUTTON_R && !buttonR_last_state){
    mode++;
    if(mode > SIDE){
      mode = 0;
    }
  }
  if(data_in.BUTTON_L && !buttonL_last_state){
    mode--;
    if(mode < 0){
      mode = SIDE;
    }
  }
  if(data_in.BUTTON_X && !buttonX_last_state){
    mode = 4;
  }
  buttonL_last_state = data_in.BUTTON_L;
  buttonR_last_state = data_in.BUTTON_R;
  buttonX_last_state = data_in.BUTTON_X;
  // Y: zero the odometry (current position becomes x = y = yaw = 0)
  if(data_in.BUTTON_Y && !buttonY_last_state){
    odom_reset();
  }
  buttonY_last_state = data_in.BUTTON_Y;

  // Racing-game controls: RT gas, LT brake/reverse, left stick steers.
  // In the calibration menu the controller is ignored: no speed (link_ok =
  // false also resets the throttle state), mode and steering come from the menu.
  // In the PID menu the wheels point straight (Ackerman, no steering) and the
  // motors only run its tests
  bool any_menu = menu.active || pid_menu.active;
  int drive_mode = menu.active ? menu.mode : (pid_menu.active ? ACKERMAN : mode);
  float velocity_cmd = drive_speed_cmd(data_in, link_ok && !any_menu);
  float steering_cmd = menu.active ? menu.steer_deg : (pid_menu.active ? 0.0f : drive_steering_cmd(data_in));
  controller.set_target_vel(velocity_cmd);
  controller.set_target_steering_angle(steering_cmd);
  // Compute wheel angles/speeds after the targets are set (no one-loop lag)
  controller.setState(drive_mode);

  // Steering: limits and staggering are handled inside SteeringServos
  float steer_target[WHEEL_COUNT] = {
    controller.rover.steering_angle_left_front  * 180 / _PI,
    controller.rover.steering_angle_right_front * 180 / _PI,
    controller.rover.steering_angle_left_back   * 180 / _PI,
    controller.rover.steering_angle_right_back  * 180 / _PI,
  };
  steering.set_pose(pose_for_mode(drive_mode));
  static const int NO_HOLDS[WHEEL_COUNT] = {0, 0, 0, 0};
  steering.set_holds(menu.active ? menu.hold_us : NO_HOLDS);
  steering.update(steer_target);

  // Don't drive while the wheels are still swinging into position
  // (e.g. switching into spin or side mode), or in the calibration menu
  if(steering.moving() || any_menu){
    controller.set_all_wheel_speeds(0.0f);
  }

  float vel1 = lpf_vel1(encoder1.getVelocity())*M1_POL;
  float vel2 = lpf_vel2(encoder2.getVelocity())*M2_POL;
  float vel3 = lpf_vel3(encoder3.getVelocity())*M3_POL;
  float vel4 = lpf_vel4(encoder4.getVelocity())*M4_POL;

  // Wheel order LF, RF, LB, RB = encoder/motor 4, 2, 3, 1
  float vel_w[4] = {vel4, vel2, vel3, vel1};
  float target_w[4] = {controller.rover.velocity_left_front, controller.rover.velocity_right_front,
                       controller.rover.velocity_left_back,  controller.rover.velocity_right_back};
  // IMU: one new sample per data-ready interrupt (200 Hz). "Stationary"
  // (nothing commanded, wheels stopped) lets it keep the gyro bias up to date.
  bool stationary = true;
  for(int w = 0; w < 4; w++){
    if(fabsf(target_w[w]) > 1e-3f || fabsf(vel_w[w]) > WHEEL_STOP_VEL) stationary = false;
  }
  imu_update(stationary);
  const ImuState &imu = imu_state();

  // Tip-over: roll or pitch past TIP_ANGLE_DEG for TIP_TIME_MS cuts the
  // motors until the rover is back within TIP_RESET_DEG
  static bool tipped = false;
  static uint32_t tip_since_ms = 0;
  if(imu.ok){
    float tilt = max(fabsf(imu.roll), fabsf(imu.pitch)) * RAD_TO_DEG;
    if(!tipped){
      if(tilt < TIP_ANGLE_DEG) tip_since_ms = millis();
      else if(millis() - tip_since_ms > TIP_TIME_MS) tipped = true;
    }else if(tilt < TIP_RESET_DEG){
      tipped = false;
      tip_since_ms = millis();
    }
  }

  float out_w[4];   // PWM, forward positive
  if(tipped){
    for(int w = 0; w < 4; w++){ wheel_ctrl[w].reset(); out_w[w] = 0.0f; }
  }else if(pid_menu.active){
    pid_test_update(pid_menu.seq, pid_menu.test, pid_menu.value, steering.moving(),
                    vel_w, wheel_ctrl, target_w, out_w);
  }else{
    for(int w = 0; w < 4; w++) out_w[w] = wheel_ctrl[w].update(target_w[w], vel_w[w]);
  }

  // Motor 4 (LF) is wired the other way round
  float pwm_ctrl4 = -out_w[0];
  float pwm_ctrl2 =  out_w[1];
  float pwm_ctrl3 =  out_w[2];
  float pwm_ctrl1 =  out_w[3];

  int failed = 0;
  failed += !motor_1.write(pwm_ctrl1 < 0, int(fabs(pwm_ctrl1)));
  failed += !motor_2.write(pwm_ctrl2 < 0, int(fabs(pwm_ctrl2)));
  failed += !motor_3.write(pwm_ctrl3 < 0, int(fabs(pwm_ctrl3)));
  failed += !motor_4.write(pwm_ctrl4 < 0, int(fabs(pwm_ctrl4)));
  motor_errors += failed;

  // Odometry from the wheel speeds/angles actually seen this loop
  static uint32_t last_odom_us = micros();
  float odom_dt = (start_us - last_odom_us) * 1e-6f;
  last_odom_us = start_us;
  float steer_now[4] = {steering.output_deg(0), steering.output_deg(1),
                        steering.output_deg(2), steering.output_deg(3)};
  odom_update(vel_w, steer_now, out_w, imu.ok && imu.calibrated, imu.yaw, imu.wz, odom_dt);
  const OdomState &od = odom_state();

  // Snapshot for core 0 (telemetry + serial debug). Battery is filled in there.
  TelemetryData tel;
  tel.t_ms      = millis();
  tel.mode      = controller.getCurrentState();
  tel.speed_cmd = velocity_cmd;
  tel.steer_cmd = steering_cmd;
  tel.link      = link_ok;
  tel.loop_us   = micros() - start_us;   // time spent on control work this loop
  tel.bat_v     = 0.0f;
  tel.bat_pct   = 0.0f;
  // Wheel order: LF, RF, LB, RB (motor/encoder 4, 2, 3, 1)
  tel.wheel[0] = {target_w[0], vel_w[0], out_w[0], steering.output_deg(0), steering.output_us(0)};
  tel.wheel[1] = {target_w[1], vel_w[1], out_w[1], steering.output_deg(1), steering.output_us(1)};
  tel.wheel[2] = {target_w[2], vel_w[2], out_w[2], steering.output_deg(2), steering.output_us(2)};
  tel.wheel[3] = {target_w[3], vel_w[3], out_w[3], steering.output_deg(3), steering.output_us(3)};
  tel.x = od.x;   tel.y = od.y;   tel.yaw = od.yaw;
  tel.vx = od.vx; tel.vy = od.vy; tel.wz = od.wz;
  tel.imu    = !imu.ok ? 0 : (imu.calibrated ? 2 : 1);
  tel.roll   = imu.roll;
  tel.pitch  = imu.pitch;
  tel.tipped = tipped;
  shared_put_telemetry(tel);

  // Fixed-rate loop: wait for the next CONTROL_PERIOD_US tick
  next_us += CONTROL_PERIOD_US;
  int32_t wait_us = (int32_t)(next_us - micros());
  if(wait_us > 0){
    delayMicroseconds(wait_us);
  }else{
    next_us = micros();   // overran: don't try to catch up
  }
}

void update_encoders(){
    encoder1.update();
    encoder2.update();
    encoder3.update();
    encoder4.update();
}
