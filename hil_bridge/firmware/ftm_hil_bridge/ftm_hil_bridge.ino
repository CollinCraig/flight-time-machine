/*
 * Flight Time-Machine HIL bridge
 * Target: Arduino UNO R4 WiFi with the UNO R4 HIL shield and an LSM6DSOX breakout.
 * Dependencies: Wire.h (arduino:renesas_uno core) and the Arduino Servo library only.
 *
 * The bridge sits between a PC running `ftm hil ...` and the bench. It speaks the framed
 * binary protocol in ftm_protocol.h over the USB serial port at 115200 baud:
 *
 *   host to device  HEARTBEAT, IMU_INJECT (bias, noise, clipping), GPS_FAULT (dropout or
 *                   glitch trigger), BATT_SIM (sag simulation), REPLAY_SAMPLE (recorded
 *                   flight samples), CLEAR_FAULTS, REQUEST_STATUS
 *   device to host  ACK, STATUS (2 Hz), IMU_STATE (50 Hz), FAULT_EVENT
 *
 * All protocol logic lives in ftm_core.h, which is plain C and is also compiled and tested
 * on a PC. This file only does hardware I/O.
 *
 * Safety behaviour:
 *   - SIM STOP (D2 to GND) latches at once: every injection and the replay source are
 *     dropped, new injections and replay samples are refused with ACK DENIED, the red LED
 *     stays on. Only CLEAR_FAULTS with the button released unlatches it.
 *   - Host watchdog: 1500 ms without a valid frame drops every injection and the replay
 *     source. The red LED blinks until the host is back.
 *   - The servo output on D10 is held at the safe angle and is never commanded.
 *   - The serial port runs at 115200 baud only. Never open it at 1200 baud: on the UNO R4
 *     that is the bootloader touch: the sketch stops and the board waits for an upload.
 */
#include <Servo.h>
#include <Wire.h>

#include "ftm_core.h"

/* ===================== Feature toggles ===================== */
#define ENABLE_LSM6DSOX       1       // Set 0 to run without the I2C IMU (IMU_STATE then reports zeros)
#define LSM6DSOX_BUS_MODE     0       // 0 = AUTO (Wire A4/A5, then Wire1 Qwiic), 1 = Wire, 2 = Wire1
#define ENABLE_SERVO_HOLD     1       // Hold the D10 servo at SAFE_ANGLE (it is never moved)
#define PIN_GPS_FAULT_OUT     (-1)    // Optional: a free digital pin (for example 7) driven HIGH during a GPS fault

/* ===================== Pin map (UNO R4 HIL shield) ===================== */
#define PIN_SIM_STOP          2       // Pushbutton to GND (INPUT_PULLUP, active low, interrupt)
#define PIN_POT_BATT          A0      // 10k potentiometer wiper, mapped to 12.80 V .. 16.80 V (4S pack)
#define PIN_LED_RED           8       // Red: SIM STOP latched (solid) or host watchdog expired (blinking)
#define PIN_LED_GREEN         9       // Green: host link alive (solid), replay stream active (blinking)
#define PIN_SERVO             10      // SG90 signal, held at SAFE_ANGLE

/* ===================== Constants ===================== */
#define SAFE_ANGLE            0
#define BATT_MIN_MV           12800L
#define BATT_SPAN_MV          4000L
#define IMU_RETRY_PERIOD_MS   500UL
#define LED_BLINK_PERIOD_MS   250UL

static const uint8_t LSM6DSOX_ADDR_PRIMARY = 0x6A;
static const uint8_t LSM6DSOX_ADDR_ALT     = 0x6B;
static const uint8_t REG_WHO_AM_I          = 0x0F;   // Expect 0x6C
static const uint8_t REG_CTRL1_XL          = 0x10;   // 0x48 -> 104 Hz, +-4 g (0.122 mg/LSB)
static const uint8_t REG_CTRL2_G           = 0x11;   // 0x44 -> 104 Hz, +-500 dps (17.50 mdps/LSB)
static const uint8_t REG_CTRL3_C           = 0x12;   // 0x44 -> BDU = 1, IF_INC = 1
static const uint8_t REG_OUTX_L_G          = 0x22;   // 12 bytes: gyro XYZ, then accel XYZ

static ftm_core_t core;
static Servo holdServo;
static TwoWire *activeWire = NULL;
static uint8_t activeImuAddr = 0;
static unsigned long lastImuRetryMs = 0;
static volatile bool simStopEdge = false;

static void onSimStopInterrupt() {
  simStopEdge = true;
}

/* ===================== LSM6DSOX, direct STOP-safe I2C ===================== */
#if ENABLE_LSM6DSOX
static bool i2cWriteReg(TwoWire *bus, uint8_t addr, uint8_t reg, uint8_t val) {
  bus->beginTransmission(addr);
  bus->write(reg);
  bus->write(val);
  return bus->endTransmission(true) == 0;
}

static bool probeAndInitBus(TwoWire *bus, uint8_t addr) {
  bus->beginTransmission(addr);
  bus->write(REG_WHO_AM_I);
  if (bus->endTransmission(true) != 0) return false;
  if (bus->requestFrom((int)addr, 1, 1) != 1) return false;
  if (bus->read() != 0x6C) return false;
  if (!i2cWriteReg(bus, addr, REG_CTRL3_C, 0x44)) return false;
  if (!i2cWriteReg(bus, addr, REG_CTRL1_XL, 0x48)) return false;
  if (!i2cWriteReg(bus, addr, REG_CTRL2_G, 0x44)) return false;
  activeWire = bus;
  activeImuAddr = addr;
  return true;
}

static bool initImu() {
  const uint8_t addrs[2] = { LSM6DSOX_ADDR_PRIMARY, LSM6DSOX_ADDR_ALT };
#if (LSM6DSOX_BUS_MODE == 0) || (LSM6DSOX_BUS_MODE == 1)
  for (uint8_t i = 0; i < 2; ++i) {
    if (probeAndInitBus(&Wire, addrs[i])) return true;
  }
#endif
#if ((LSM6DSOX_BUS_MODE == 0) || (LSM6DSOX_BUS_MODE == 2)) && (WIRE_INTERFACES_COUNT > 1)
  for (uint8_t i = 0; i < 2; ++i) {
    if (probeAndInitBus(&Wire1, addrs[i])) return true;
  }
#endif
  activeWire = NULL;
  return false;
}

static bool readImuSample() {
  if (activeWire == NULL) return false;
  activeWire->beginTransmission(activeImuAddr);
  activeWire->write(REG_OUTX_L_G);
  if (activeWire->endTransmission(true) != 0) return false;
  if (activeWire->requestFrom((int)activeImuAddr, 12, 1) != 12) return false;
  uint8_t b[12];
  for (uint8_t i = 0; i < 12; ++i) b[i] = activeWire->read();
  for (uint8_t axis = 0; axis < 3; ++axis) {
    int16_t rawGyro = (int16_t)(b[2 * axis] | (b[2 * axis + 1] << 8));
    int16_t rawAccel = (int16_t)(b[6 + 2 * axis] | (b[7 + 2 * axis] << 8));
    // 17.50 mdps/LSB is 0.175 tenths of a degree per second; 0.122 mg/LSB.
    core.sensor_gyro_ddps[axis] = ftm_core_i16(((int32_t)rawGyro * 175L) / 1000L);
    core.sensor_accel_mg[axis] = ftm_core_i16(((int32_t)rawAccel * 122L) / 1000L);
  }
  return true;
}
#endif

static uint16_t readPotMillivolts() {
  long raw = analogRead(PIN_POT_BATT);
  if (raw < 0L) raw = 0L;
  if (raw > 1023L) raw = 1023L;
  return (uint16_t)(BATT_MIN_MV + ((raw * BATT_SPAN_MV + 511L) / 1023L));
}

static void updateIndicators(unsigned long nowMs) {
  bool blink = ((nowMs / LED_BLINK_PERIOD_MS) & 1UL) != 0;
  bool red = core.sim_stop_latched ? true : (core.watchdog_expired ? blink : false);
  bool linkUp = core.watchdog_armed && !core.watchdog_expired && !core.sim_stop_latched;
  bool green = linkUp ? (ftm_core_replay_active(&core) ? blink : true) : false;
  bool injecting = core.inject_on || core.batt_on || core.gps_mode != FTM_GPS_OK;
  digitalWrite(PIN_LED_RED, red ? HIGH : LOW);
  digitalWrite(PIN_LED_GREEN, green ? HIGH : LOW);
  digitalWrite(LED_BUILTIN, injecting ? HIGH : LOW);
#if PIN_GPS_FAULT_OUT >= 0
  digitalWrite(PIN_GPS_FAULT_OUT, core.gps_mode != FTM_GPS_OK ? HIGH : LOW);
#endif
}

/* ===================== Arduino entry points ===================== */
void setup() {
  pinMode(PIN_SIM_STOP, INPUT_PULLUP);
  pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(LED_BUILTIN, OUTPUT);
#if PIN_GPS_FAULT_OUT >= 0
  pinMode(PIN_GPS_FAULT_OUT, OUTPUT);
  digitalWrite(PIN_GPS_FAULT_OUT, LOW);
#endif
  analogReadResolution(10);

#if ENABLE_SERVO_HOLD
  holdServo.attach(PIN_SERVO);
  holdServo.write(SAFE_ANGLE);
#endif

  attachInterrupt(digitalPinToInterrupt(PIN_SIM_STOP), onSimStopInterrupt, FALLING);

  Serial.begin(FTM_BAUD);
  unsigned long waitStart = millis();
  while (!Serial && (millis() - waitStart < 1500UL)) {}

  ftm_core_init(&core);
  core.imu_ok = 0;
  core.sensor_accel_mg[2] = 0;

#if ENABLE_LSM6DSOX
  #if (LSM6DSOX_BUS_MODE == 0) || (LSM6DSOX_BUS_MODE == 1)
    Wire.begin();
    Wire.setClock(100000UL);
  #endif
  #if ((LSM6DSOX_BUS_MODE == 0) || (LSM6DSOX_BUS_MODE == 2)) && (WIRE_INTERFACES_COUNT > 1)
    Wire1.begin();
    Wire1.setClock(100000UL);
  #endif
  core.imu_ok = initImu() ? 1 : 0;
#endif

  core.pot_mv = readPotMillivolts();
  lastImuRetryMs = millis();
}

void loop() {
  unsigned long nowMs = millis();

  // 1. Bytes from the host. The core answers into its own transmit queue.
  uint8_t chunk[64];
  int waiting = Serial.available();
  while (waiting > 0) {
    int count = 0;
    while (waiting > 0 && count < (int)sizeof(chunk)) {
      chunk[count++] = (uint8_t)Serial.read();
      --waiting;
    }
    ftm_core_receive(&core, chunk, (uint16_t)count);
    waiting = Serial.available();
  }

  // 2. Hardware inputs. A press shorter than one loop pass is still caught by the interrupt.
  bool pressed = digitalRead(PIN_SIM_STOP) == LOW;
  noInterrupts();
  bool edge = simStopEdge;
  simStopEdge = false;
  interrupts();
  core.sim_stop_pressed = (pressed || edge) ? 1 : 0;

  if (ftm_core_imu_due(&core, nowMs)) {
#if ENABLE_LSM6DSOX
    if (core.imu_ok) {
      if (!readImuSample()) core.imu_ok = 0;
    } else if (nowMs - lastImuRetryMs >= IMU_RETRY_PERIOD_MS) {
      lastImuRetryMs = nowMs;
      core.imu_ok = initImu() ? 1 : 0;
    }
#endif
    core.pot_mv = readPotMillivolts();
  }

  // 3. Protocol time step. At most one frame leaves per pass, spaced by FTM_TX_GAP_MS.
  uint8_t out[FTM_TX_SLOT_BYTES];
  uint8_t length = ftm_core_tick(&core, (uint32_t)nowMs, out);
  core.sim_stop_pressed = pressed ? 1 : 0;
  if (length) Serial.write(out, length);

  updateIndicators(nowMs);
}
