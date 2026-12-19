// RocketComputer — flight computer firmware
// Board: Adafruit Feather RP2040 RFM95 (915 MHz), Earle Philhower Arduino core.
//
// Sensors:
//   GPS       — UART0: GPIO0 (TX from FC view = module RX), GPIO1 (RX) via Serial1
//   BMP390    — STEMMA QT I2C (Wire: SDA=GPIO2, SCL=GPIO3), addr 0x77
//   LSM6DSOX  — STEMMA QT I2C (Wire), addr 0x6A
// Pyro channels (active-high, driven through external MOSFET/switch):
//   DROGUE=GPIO9, MAIN=GPIO10, AIRSTART=GPIO11
//
// LoRa: transmit telemetry to the receive-only bridge. Bluetooth: HM-10 UART
// on Serial2 (GP24 TX -> module RX, GP25 RX <- module TX, common ground).
// Set BT_BAUD to the module's configured UART rate. In READY, opening the USB
// Serial Monitor shows a UART snapshot every 2 s. D25fall/D24fall indicate
// at least one falling edge since the previous snapshot. RX/TX are byte totals;
// the hex tails are the last bytes read from / accepted by the FC's UART.
// Define FC_USB_BENCH_COMMANDS to also accept local USB bench commands.
// Bluetooth commands are newline-terminated: PING, STATUS, CFG?, SET <key>
// <value>, SAVECFG, START, ARM, DISARM, RESET. SET/SAVECFG require READY.
// START calibrates, ARM requires INIT, DISARM requires ARMED, RESET requires INIT.
// The GUI prefixes requests with @ + 8 hex digits + a space; each reply echoes
// that prefix. Plain command lines also work from a BLE UART terminal.

// Telemetry packet (little-endian, must match PACKET_FMT in groundStation.py):
//   "RC" | u32 time_ms | i32 alt_cm | i16 vel_cmps | i32 lat_1e7 | i32 lon_1e7
//   | u8 state | i16 roll_centi | i16 pitch_centi | i16 yaw_centi | u8 xor_checksum
//
// Required libraries: RadioHead, Adafruit BMP3XX, Adafruit LSM6DS,
// Adafruit Unified Sensor, TinyGPSPlus.

#include <SPI.h>
#include <RH_RF95.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BMP3XX.h>
#include <Adafruit_LSM6DSOX.h>
#include <TinyGPSPlus.h>
#include <EEPROM.h>
#include <hardware/gpio.h>
#include <hardware/structs/io_bank0.h>
#include <stdarg.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#ifndef ARDUINO_ADAFRUIT_FEATHER_RP2040_RFM
#error "Select Tools > Board > Raspberry Pi RP2040 Boards > Adafruit Feather RP2040 RFM"
#endif

// ---------------- Pins ----------------
static constexpr uint8_t RADIO_CS = 16;
static constexpr uint8_t RADIO_DIO0 = 21;
static constexpr uint8_t RADIO_RST = 17;
static constexpr uint8_t LED_PIN = 13;
static constexpr uint8_t PIN_MAIN = 10;
static constexpr uint8_t PIN_DROGUE = 9;
static constexpr uint8_t PIN_AIRSTART = 11;
static constexpr uint32_t GPS_BAUD = 9600;  // change if your module is configured otherwise

static constexpr uint8_t BT_TX = 24, BT_RX = 25;
static constexpr uint32_t BT_BAUD = 9600;

// ---------------- Timing ----------------
static constexpr float RADIO_MHZ = 915.0f;
static constexpr uint32_t CYCLE_MS = 250;        // preflight telemetry cadence
static constexpr uint32_t FLIGHT_CYCLE_MS = 500; // TX-only cadence from ARMED on
static constexpr uint16_t TX_TIMEOUT_MS = 500;
static constexpr uint32_t CALIBRATION_MS = 5000; // 5 s gyro/pressure baseline capture

// ---------------- Flight estimation constants ----------------
static constexpr float GRAVITY_MPS2 = 9.81f;
static constexpr float BARO_REARM_MPS = 100.0f;    // |v| below this in COAST -> baro re-arms
static constexpr float BOOST_END_ACCEL_TOL = 3.0f; // |anet - 1g| < this = burn over
static constexpr uint32_t BOOST_END_CONFIRM_MS = 200;
static constexpr float TILT_CORRECT_TOL = 2.0f;    // |anet - 1g| small enough to trust accel tilt
static constexpr float TILT_CORRECT_GAIN = 0.02f;  // per-sample blend toward accel attitude
static constexpr float ATT_CLAMP_RAD = 1.5f;       // ~86 deg, keeps Euler integration sane

// ---------------- Flight config ----------------
// Field order/names must match SETTINGS_KEYS in groundStation.py.
struct FlightConfig {
  float    launch_alt_gain_m;
  float    launch_anet_thresh;
  uint32_t launch_confirm_ms;
  uint32_t min_time_after_arm_ms;
  uint32_t armed_idle_timeout_ms;
  uint32_t apogee_min_ms;
  uint32_t apogee_confirm_ms;
  float    apogee_vneg_thresh;
  uint32_t drogue_min_ms;
  uint32_t drogue_max_ms;
  float    main_deploy_alt_m;
  uint32_t main_min_ms;
  uint32_t main_max_ms;
  uint8_t  airstart_enabled;
  uint32_t airstart_ms_after_launch;
  uint32_t ground_baro_stable_ms;
  float    ground_baro_thresh_pa;
  float    ground_alt_near_m;
  uint32_t ground_alt_hold_ms;
  uint32_t pyro_pulse_ms;
  float    drogue_overspeed_mps;
};

static const FlightConfig CFG_DEFAULTS = {
  10.0f,    // launch_alt_gain_m
  15.0f,    // launch_anet_thresh (m/s^2)
  100,      // launch_confirm_ms
  5000,     // min_time_after_arm_ms
  300000,   // armed_idle_timeout_ms (5 min)
  8000,     // apogee_min_ms
  1000,     // apogee_confirm_ms
  -2.0f,    // apogee_vneg_thresh (m/s)
  2000,     // drogue_min_ms
  30000,    // drogue_max_ms
  300.0f,   // main_deploy_alt_m
  3000,     // main_min_ms
  120000,   // main_max_ms
  0,        // airstart_enabled
  0,        // airstart_ms_after_launch
  2000,     // ground_baro_stable_ms
  5.0f,     // ground_baro_thresh_pa
  10.0f,    // ground_alt_near_m
  3000,     // ground_alt_hold_ms
  1000,     // pyro_pulse_ms
  50.0f,    // drogue_overspeed_mps
};

// Key table for CFG? / SET (name, type, offset into FlightConfig)
enum CfgType : uint8_t { T_U32, T_F32, T_BOOL };
struct CfgKey { const char* name; CfgType type; uint16_t offset; };

#define CK(n, t) { #n, t, (uint16_t)offsetof(FlightConfig, n) }
static const CfgKey CFG_KEYS[] = {
  CK(launch_alt_gain_m, T_F32),
  CK(launch_anet_thresh, T_F32),
  CK(launch_confirm_ms, T_U32),
  CK(min_time_after_arm_ms, T_U32),
  CK(armed_idle_timeout_ms, T_U32),
  CK(apogee_min_ms, T_U32),
  CK(apogee_confirm_ms, T_U32),
  CK(apogee_vneg_thresh, T_F32),
  CK(drogue_min_ms, T_U32),
  CK(drogue_max_ms, T_U32),
  CK(main_deploy_alt_m, T_F32),
  CK(main_min_ms, T_U32),
  CK(main_max_ms, T_U32),
  CK(airstart_enabled, T_BOOL),
  CK(airstart_ms_after_launch, T_U32),
  CK(ground_baro_stable_ms, T_U32),
  CK(ground_baro_thresh_pa, T_F32),
  CK(ground_alt_near_m, T_F32),
  CK(ground_alt_hold_ms, T_U32),
  CK(pyro_pulse_ms, T_U32),
  CK(drogue_overspeed_mps, T_F32),
};
static constexpr uint8_t CFG_KEY_COUNT = sizeof(CFG_KEYS) / sizeof(CFG_KEYS[0]);

// Flash persistence: magic + version + struct + CRC16
static constexpr uint32_t CFG_MAGIC = 0x52434647;  // "RCFG"
static constexpr uint8_t CFG_VERSION = 2;          // v2: new defaults + drogue_overspeed_mps
static constexpr int EEPROM_SIZE = 4096;

static uint16_t crc16_ccitt(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (int b = 0; b < 8; b++) {
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
  }
  return crc;
}

static FlightConfig cfg;

static void loadConfig() {
  EEPROM.begin(EEPROM_SIZE);
  uint32_t magic = 0;
  uint8_t version = 0;
  EEPROM.get(0, magic);
  EEPROM.get(4, version);
  FlightConfig tmp;
  EEPROM.get(8, tmp);
  uint16_t storedCrc = 0;
  EEPROM.get(8 + sizeof(FlightConfig), storedCrc);
  if (magic == CFG_MAGIC && version == CFG_VERSION &&
      crc16_ccitt(reinterpret_cast<const uint8_t*>(&tmp), sizeof(tmp)) == storedCrc) {
    cfg = tmp;
    Serial.println("[FC] config loaded from flash");
  } else {
    cfg = CFG_DEFAULTS;
    Serial.println("[FC] no valid flash config; using defaults");
  }
}

static bool saveConfig() {
  EEPROM.put(0, CFG_MAGIC);
  EEPROM.put(4, CFG_VERSION);
  EEPROM.put(8, cfg);
  uint16_t crc = crc16_ccitt(reinterpret_cast<const uint8_t*>(&cfg), sizeof(cfg));
  EEPROM.put(8 + sizeof(FlightConfig), crc);
  return EEPROM.commit();
}

// ---------------- State machine ----------------
// 12 states; indices are the state byte in the telemetry packet and must match
// STATE_NAMES in groundStation.py (COAST inserted after BOOST).
enum FlightState : uint8_t {
  ST_READY = 0, ST_CALIBRATING, ST_INIT, ST_ARMED, ST_BOOST, ST_COAST, ST_APOGEE,
  ST_DEPLOY_DROGUE, ST_DROGUE_DESCENT, ST_DEPLOY_MAIN, ST_MAIN_DESCENT, ST_FINISHED
};

static FlightState state = ST_READY;
static bool reportControlState = true;
static uint32_t stateEnteredMs = 0;
static uint32_t armedAtMs = 0;
static uint32_t launchMs = 0;        // T0, set at launch detect
static uint32_t drogueFiredMs = 0;

static void setState(uint8_t s) {  // uint8_t, not FlightState: Arduino's auto-generated
  FlightState ns = (FlightState)s; // prototype lands before the enum is declared
  if (ns == state) return;
  // Notify BLE controls upon calibration, arm/disarm, or leaving pad control.
  if (state <= ST_ARMED || ns <= ST_ARMED) reportControlState = true;
  state = ns;
  stateEnteredMs = millis();
  Serial.print("[FC] state -> ");
  Serial.println((int)state);
}

static bool settingsUnlocked() {
  return state == ST_READY;  // INIT is read-only per plan
}

// ---------------- Hardware ----------------
RH_RF95 radio(RADIO_CS, RADIO_DIO0);
Adafruit_BMP3XX bmp;
// The Adafruit LSM6DSOX initializer polls SW_RESET without a deadline after
// WHO_AM_I succeeds. Keep the driver's normal configuration and data path,
// but bound that wait so a stuck IMU can be reported over the control link.
class FlightLSM6DSOX : public Adafruit_LSM6DSOX {
public:
  bool initFault = false;

private:
  bool _init(int32_t sensorId) override {
    if (chipID() != LSM6DSOX_CHIP_ID) return false;
    initFault = true;
    Adafruit_BusIO_Register ctrl3(i2c_dev, LSM6DSOX_CTRL3_C);
    Adafruit_BusIO_Register ctrl9(i2c_dev, LSM6DSOX_CTRL9_XL);
    uint32_t reg = ctrl3.read();
    if (reg > 255 || !ctrl3.write(reg | 0x01)) return false;
    uint32_t started = millis();
    do {
      delay(1);
      reg = ctrl3.read();
      if (reg > 255) return false;
      if (!(reg & 0x01)) break;
    } while (millis() - started < 100);
    if (reg & 0x01) return false;

    if (!ctrl3.write(reg | 0x40)) return false;  // block data update
    reg = ctrl9.read();
    if (reg > 255 || !ctrl9.write(reg | 0x02)) return false;  // disable I3C
    _sensorid_accel = sensorId;
    _sensorid_gyro = sensorId + 1;
    _sensorid_temp = sensorId + 2;
    Adafruit_LSM6DS::_init(sensorId);  // common Adafruit range/rate and event setup
    initFault = false;
    return true;
  }
};
FlightLSM6DSOX lsm;
TinyGPSPlus gps;

static bool bmpOk = false;
static bool imuOk = false;

// Live sensor-derived values
static float groundPressureHpa = 1013.25f;  // refined during CALIBRATING
static float relAlt = 0.0f;                 // m above pad (active source estimate)
static float vel = 0.0f;                    // m/s vertical (active source estimate)
static float roll = 0.0f, pitch = 0.0f, yaw = 0.0f;  // degrees
static float anet = 0.0f;                   // |accel| m/s^2
static float pressurePa = 0.0f, temperatureC = 0.0f;
static uint32_t lastAltSampleMs = 0;
static bool haveAltSample = false;

// Estimation internals
static float gyroBias[3] = { 0.0f, 0.0f, 0.0f };  // rad/s, captured in CALIBRATING
static float fltRoll = 0.0f, fltPitch = 0.0f, fltYaw = 0.0f;  // rad, gyro-integrated in BOOST/COAST
static float baroOffset = 0.0f;   // m, pins baro alt to IMU alt at re-arm (no step)
static bool baroRearmed = true;   // false between launch and baro re-arm in COAST
static uint32_t lastImuMs = 0;
static uint32_t lastAttMs = 0;

// Calibration accumulators
static double calPressureSum = 0.0;
static uint32_t calSamples = 0;
static double calGyroSum[3] = { 0.0, 0.0, 0.0 };
static uint32_t calGyroSamples = 0;

// Sustained-condition trackers (0 = condition not currently held)
static uint32_t launchCandMs = 0;
static uint32_t coastCandMs = 0;
static uint32_t apogeeCandMs = 0;
static uint32_t groundCandMs = 0;

// Pyro channels: active-high pulse, non-blocking
struct PyroChannel { uint8_t pin; uint32_t offAtMs; };
static PyroChannel pyros[] = {
  { PIN_DROGUE, 0 },
  { PIN_MAIN, 0 },
  { PIN_AIRSTART, 0 },
};
static void firePyro(uint8_t idx, uint32_t pulseMs) {
  if (idx >= sizeof(pyros) / sizeof(pyros[0])) return;
  digitalWrite(pyros[idx].pin, HIGH);
  pyros[idx].offAtMs = millis() + pulseMs;
  Serial.print("[FC] PYRO fired ch="); Serial.println(idx);
}
static void updatePyros(uint32_t now) {
  for (auto& p : pyros) {
    if (p.offAtMs && (int32_t)(now - p.offAtMs) >= 0) {
      digitalWrite(p.pin, LOW);
      p.offAtMs = 0;
    }
  }
}

// One complete Bluetooth response at a time, including all CFG lines. Drain
// only into free UART FIFO slots so a slow module never stalls the flight loop.
static char btReply[2048];
static size_t replyRead = 0, replyEnd = 0;
static char replyPrefix[11] = ""; // "@1234abcd " or empty for terminal commands

struct ByteTrace {
  uint32_t total = 0;
  uint8_t tail[32] = {};
  uint8_t used = 0;

  void record(uint8_t value) {
    tail[total % sizeof(tail)] = value;
    ++total;
    if (used < sizeof(tail)) ++used;
  }

  void appendHex(char* dest) const {
    static const char digits[] = "0123456789abcdef";
    for (unsigned i = 0; i < used; ++i) {
      uint8_t value = tail[(total - used + i) % sizeof(tail)];
      *dest++ = digits[value >> 4];
      *dest++ = digits[value & 15];
    }
    *dest = 0;
  }
};
static ByteTrace btReceived, btTransmitted;

static void enqueueText(const char* fmt, ...) {
  size_t room = sizeof(btReply) - replyEnd;
  size_t prefixLen = strlen(replyPrefix);
  if (room <= prefixLen) return;
  memcpy(btReply + replyEnd, replyPrefix, prefixLen);
  va_list args;
  va_start(args, fmt);
  int n = vsnprintf(btReply + replyEnd + prefixLen, room - prefixLen, fmt, args);
  va_end(args);
  if (n >= 0 && (size_t)n < room - prefixLen) replyEnd += prefixLen + n;
}

static bool radioOk = false;
static uint32_t lastTxMs = 0;
static uint32_t nextCycleMs = 0;

static void reset_radio() {
  pinMode(RADIO_RST, OUTPUT);
  digitalWrite(RADIO_RST, HIGH); delay(10);
  digitalWrite(RADIO_RST, LOW); delay(10);
  digitalWrite(RADIO_RST, HIGH); delay(10);
}

// ---------------- Telemetry packet ----------------
static constexpr size_t PACKET_SIZE = 28;
// "RC" | u32 time | i32 alt_cm | i16 vel_cmps | i32 lat | i32 lon | u8 state
// | i16 roll | i16 pitch | i16 yaw | u8 xor checksum   (little-endian)
static void buildPacket(uint8_t* p) {
  memset(p, 0, PACKET_SIZE);
  p[0] = 'R'; p[1] = 'C';
  uint32_t timeMs = millis();
  int32_t altCm = (int32_t)lrintf(relAlt * 100.0f);
  int32_t v = (int32_t)lrintf(vel * 100.0f);
  int16_t velCmps = (int16_t)(v > 32000 ? 32000 : (v < -32000 ? -32000 : v));
  int32_t lat = (int32_t)0x80000000l;  // INT32_MIN = "no fix" sentinel in groundStation.py
  int32_t lon = (int32_t)0x80000000l;
  if (gps.location.isValid()) {
    lat = (int32_t)lrintf(gps.location.lat() * 1e7f);
    lon = (int32_t)lrintf(gps.location.lng() * 1e7f);
  }
  int16_t r = (int16_t)lrintf(roll * 100.0f);
  int16_t pi = (int16_t)lrintf(pitch * 100.0f);
  int16_t y = (int16_t)lrintf(yaw * 100.0f);
  memcpy(p + 2, &timeMs, 4);
  memcpy(p + 6, &altCm, 4);
  memcpy(p + 10, &velCmps, 2);
  memcpy(p + 12, &lat, 4);
  memcpy(p + 16, &lon, 4);
  p[20] = (uint8_t)state;
  memcpy(p + 21, &r, 2);
  memcpy(p + 23, &pi, 2);
  memcpy(p + 25, &y, 2);
  uint8_t cs = 0;
  for (int i = 0; i < PACKET_SIZE - 1; i++) cs ^= p[i];
  p[27] = cs;
}

// ---------------- Commands ----------------
static void dumpCfg() {
  for (uint8_t i = 0; i < CFG_KEY_COUNT; i++) {
    const CfgKey& k = CFG_KEYS[i];
    const uint8_t* base = reinterpret_cast<const uint8_t*>(&cfg) + k.offset;
    if (k.type == T_U32) {
      enqueueText("CFG %s %lu\n", k.name, (unsigned long)*reinterpret_cast<const uint32_t*>(base));
    } else if (k.type == T_F32) {
      enqueueText("CFG %s %.6g\n", k.name, (double)*reinterpret_cast<const float*>(base));
    } else {
      enqueueText("CFG %s %u\n", k.name, (unsigned)*base);
    }
  }
  enqueueText("CFG END\n");
}

static const CfgKey* findKey(const char* name);  // keep Arduino from hoisting this before CfgKey
static const CfgKey* findKey(const char* name) {
  for (uint8_t i = 0; i < CFG_KEY_COUNT; i++) {
    if (strcmp(CFG_KEYS[i].name, name) == 0) return &CFG_KEYS[i];
  }
  return nullptr;
}

static void handleCommand(const char* line) {
  char buf[96];
  strncpy(buf, line, sizeof(buf) - 1);
  buf[sizeof(buf) - 1] = '\0';

  char* save = nullptr;
  char* cmd = strtok_r(buf, " \t", &save);
  if (!cmd) return;

  if (strcmp(cmd, "SET") != 0 && strtok_r(nullptr, " \t", &save)) {
    enqueueText("NACK BAD ARGS\n"); return;
  }
  if (strcmp(cmd, "STATUS") == 0) {
    enqueueText("STATE %u\n", (unsigned)state);
  } else if (strcmp(cmd, "PING") == 0) {
    enqueueText("PONG\n");
  } else if (strcmp(cmd, "CFG?") == 0) {
    dumpCfg();
  } else if (strcmp(cmd, "SET") == 0) {
    if (!settingsUnlocked()) { enqueueText("NACK BAD STATE\n"); return; }
    char* key = strtok_r(nullptr, " \t", &save);
    char* val = strtok_r(nullptr, " \t", &save);
    if (!key || !val || strtok_r(nullptr, " \t", &save)) { enqueueText("NACK BAD ARGS\n"); return; }
    const CfgKey* k = findKey(key);
    if (!k) { enqueueText("NACK UNKNOWN KEY\n"); return; }
    char* end = nullptr;
    uint8_t* base = reinterpret_cast<uint8_t*>(&cfg) + k->offset;
    if (k->type == T_U32) {
      if (*val == '-') { enqueueText("NACK BAD VALUE\n"); return; }
      errno = 0;
      unsigned long v = strtoul(val, &end, 10);
      if (end == val || *end != '\0' || errno == ERANGE || v > UINT32_MAX) { enqueueText("NACK BAD VALUE\n"); return; }
      *reinterpret_cast<uint32_t*>(base) = (uint32_t)v;
    } else if (k->type == T_F32) {
      float v = strtof(val, &end);
      if (end == val || *end != '\0' || !isfinite(v)) { enqueueText("NACK BAD VALUE\n"); return; }
      *reinterpret_cast<float*>(base) = v;
    } else {
      if (strcmp(val, "0") == 0 || strcasecmp(val, "false") == 0 || strcasecmp(val, "off") == 0) {
        *base = 0;
      } else if (strcmp(val, "1") == 0 || strcasecmp(val, "true") == 0 || strcasecmp(val, "on") == 0) {
        *base = 1;
      } else {
        enqueueText("NACK BAD VALUE\n"); return;
      }
    }
    enqueueText("ACK SET %s\n", key);
    Serial.print("[FC] SET "); Serial.print(key); Serial.print(" = "); Serial.println(val);
  } else if (strcmp(cmd, "SAVECFG") == 0) {
    if (!settingsUnlocked()) { enqueueText("NACK BAD STATE\n"); return; }
    enqueueText(saveConfig() ? "ACK SAVECFG\n" : "NACK SAVE FAILED\n");
  } else if (strcmp(cmd, "START") == 0) {
    if (state != ST_READY) { enqueueText("NACK BAD STATE\n"); return; }
    if (lsm.initFault) { enqueueText("NACK IMU INIT FAILED\n"); return; }
    calPressureSum = 0.0;
    calSamples = 0;
    calGyroSum[0] = calGyroSum[1] = calGyroSum[2] = 0.0;
    calGyroSamples = 0;
    setState(ST_CALIBRATING);
    enqueueText("ACK START\n");
  } else if (strcmp(cmd, "ARM") == 0) {
    if (state != ST_INIT) { enqueueText("NACK BAD STATE\n"); return; }
    armedAtMs = millis();
    launchCandMs = 0;
    setState(ST_ARMED);
    enqueueText("ACK ARM\n");
  } else if (strcmp(cmd, "DISARM") == 0) {
    if (state != ST_ARMED) { enqueueText("NACK BAD STATE\n"); return; }
    setState(ST_INIT);
    enqueueText("ACK DISARM\n");
  } else if (strcmp(cmd, "RESET") == 0) {
    if (state != ST_INIT) { enqueueText("NACK BAD STATE\n"); return; }
    setState(ST_READY);
    enqueueText("ACK RESET\n");
  } else {
    enqueueText("NACK UNKNOWN CMD\n");
  }
}

// A partial or oversized command must never turn its suffix into a command.
struct CommandInput {
  char text[96];
  size_t len = 0;
  bool discard = false;
  uint32_t lastByte = 0;
};
static CommandInput btInput;
static bool readCommand(Stream& port, CommandInput& input); // Arduino prototype generator

static bool readCommand(Stream& port, CommandInput& input) {
  if (input.len && millis() - input.lastByte > 1500) input.discard = true;
  for (int i = 0; i < 96 && port.available(); ++i) {
    int c = port.read();
    if (c < 0) break;
    if (&input == &btInput) btReceived.record((uint8_t)c);
    input.lastByte = millis();
    if (c == 0x18) { // cancel a partial line, e.g. after a BLE reconnect
      input.len = 0;
      input.discard = false;
    } else if (c == '\n') {
      input.text[input.len] = 0;
      bool bad = input.discard;
      input.discard = false;
      input.len = 0;
      if (bad) { enqueueText("NACK BAD FRAME\n"); return true; }
      char* line = input.text;
      if (!*line) continue;
      if (*line == '@') {
        if (strlen(line) < 11 || line[9] != ' ' || strspn(line + 1, "0123456789abcdefABCDEF") != 8) {
          enqueueText("NACK BAD TAG\n"); return true;
        }
        memcpy(replyPrefix, line, 10);
        replyPrefix[10] = 0;
        line += 10;
      }
      handleCommand(line);
      replyPrefix[0] = 0;
      return true;
    } else if (c != '\r') {
      if ((c != '\t' && (c < 32 || c > 126)) || input.len == sizeof(input.text) - 1) input.discard = true;
      if (!input.discard) input.text[input.len++] = (char)c;
    }
  }
  return false;
}

static void pollControl() {
  if (replyRead == replyEnd) {
    replyRead = replyEnd = 0;
    if (reportControlState) {
      enqueueText("STATE %u\n", (unsigned)state);
      reportControlState = false;
    } else if (!readCommand(Serial2, btInput)) {
#ifdef FC_USB_BENCH_COMMANDS
      static CommandInput usbInput;
      if (readCommand(Serial, usbInput)) {
        Serial.write((const uint8_t*)btReply, replyEnd);
        replyEnd = 0;
      }
#endif
    }
  }
  while (replyRead < replyEnd && Serial2.availableForWrite() > 0) {
    uint8_t value = (uint8_t)btReply[replyRead];
    if (Serial2.write(value) != 1) break;  // retry this byte on the next poll
    btTransmitted.record(value);
    ++replyRead;
  }
}

// Read the RP2040's latched pad activity without installing a GPIO ISR or
// changing the UART pin functions. These two pins belong to Serial2.
static bool takeFallingEdge(uint8_t pin) {
  uint32_t mask = (uint32_t)GPIO_IRQ_EDGE_FALL << (4 * (pin % 8));
  bool seen = (io_bank0_hw->intr[pin / 8] & mask) != 0;
  if (seen) gpio_acknowledge_irq(pin, GPIO_IRQ_EDGE_FALL);
  return seen;
}

static void pollBtDiagnostics(uint32_t now) {
  static uint32_t last = 0;
  static char report[344];
  static size_t sent = 0, length = 0;
  if (state != ST_READY) { sent = length = 0; return; }
  if (sent == length && now - last >= 2000) {
    last = now;
    if (!Serial) return;
    char rxHex[65], txHex[65];
    btReceived.appendHex(rxHex);
    btTransmitted.appendHex(txHex);
    int n = snprintf(report, sizeof(report),
        "[BT] baud=%lu imu=%s muxTX/RX=%u/%u D25fall=%u D24fall=%u RX=%lu TX=%lu waitingRX=%d pendingTX=%u\n"
        "[BT] RXhex=%s\n[BT] TXhex=%s\n",
        (unsigned long)BT_BAUD, lsm.initFault ? "init-fault" : (imuOk ? "ok" : "unavailable"),
        (unsigned)gpio_get_function(BT_TX), (unsigned)gpio_get_function(BT_RX),
        (unsigned)takeFallingEdge(BT_RX), (unsigned)takeFallingEdge(BT_TX),
        (unsigned long)btReceived.total, (unsigned long)btTransmitted.total,
        Serial2.available(), (unsigned)(replyEnd - replyRead), rxHex, txHex);
    length = (n > 0 && (size_t)n < sizeof(report)) ? (size_t)n : 0;
    sent = 0;
  }
  if (sent < length) {
    if (!Serial) { sent = length; return; }
    int room = Serial.availableForWrite();
    if (room > 0) {
      size_t chunk = min((size_t)room, length - sent);
      sent += Serial.write((const uint8_t*)report + sent, chunk);
    }
  }
}

// ---------------- Estimation ----------------
// BOOST/COAST: gyro-integrated Euler attitude; body accel rotated to world,
// gravity subtracted, integrated to vertical velocity and altitude. Baro is
// ignored until re-arm (COAST, |v| < BARO_REARM_MPS), which pins the baro
// altitude to the IMU estimate once so there is no step.
static void updateImuEstimation(uint32_t now, float ax, float ay, float az,
                                float gx, float gy, float gz) {
  float dt = lastImuMs ? (now - lastImuMs) / 1000.0f : 0.0f;
  lastImuMs = now;
  if (dt <= 0.0f || dt > 0.1f) return;  // wait for a sane sample interval

  // accel tilt correction only when specific force is ~1 g (not during burn)
  if (fabsf(anet - GRAVITY_MPS2) < TILT_CORRECT_TOL) {
    float measRoll = atan2f(ay, az);
    float measPitch = atan2f(-ax, sqrtf(ay * ay + az * az));
    fltRoll += (measRoll - fltRoll) * TILT_CORRECT_GAIN;
    fltPitch += (measPitch - fltPitch) * TILT_CORRECT_GAIN;
  }

  // integrate body rates into Euler attitude
  float sr = sinf(fltRoll), cr = cosf(fltRoll);
  float sp = sinf(fltPitch), cp = cosf(fltPitch);
  fltRoll += (gx + gy * sr * tanf(fltPitch) + gz * cr * tanf(fltPitch)) * dt;
  fltPitch += (gy * cr - gz * sr) * dt;
  fltYaw += (gy * sr / cp + gz * cr / cp) * dt;
  if (fltPitch > ATT_CLAMP_RAD) fltPitch = ATT_CLAMP_RAD;
  else if (fltPitch < -ATT_CLAMP_RAD) fltPitch = -ATT_CLAMP_RAD;
  if (fltYaw > PI) fltYaw -= 2.0f * PI;
  else if (fltYaw < -PI) fltYaw += 2.0f * PI;

  // rotate body accel to world frame and subtract gravity
  sr = sinf(fltRoll); cr = cosf(fltRoll);
  sp = sinf(fltPitch); cp = cosf(fltPitch);
  float sy = sinf(fltYaw), cy = cosf(fltYaw);
  float wz = -sp * ax + sr * cp * ay + cr * cp * az;
  float azWorld = wz - GRAVITY_MPS2;
  vel += azWorld * dt;
  relAlt += vel * dt;

  roll = fltRoll * RAD_TO_DEG;
  pitch = fltPitch * RAD_TO_DEG;
  yaw = fltYaw * RAD_TO_DEG;
}

// ---------------- Sensors ----------------
static void initSensors() {
  Serial.println("[FC] Starting BMP390");
  if (bmp.begin_I2C(BMP3XX_DEFAULT_ADDRESS, &Wire)) {
    bmp.setTemperatureOversampling(BMP3_OVERSAMPLING_2X);
    bmp.setPressureOversampling(BMP3_OVERSAMPLING_4X);
    bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_3);
    bmpOk = true;
    Serial.println("[FC] BMP390 OK");
  } else {
    Serial.println("[FC] WARN BMP390 not found");
  }
  Serial.println("[FC] Starting LSM6DSOX");
  if (lsm.begin_I2C(LSM6DS_I2CADDR_DEFAULT, &Wire)) {
    lsm.setAccelRange(LSM6DS_ACCEL_RANGE_16_G);
    lsm.setGyroRange(LSM6DS_GYRO_RANGE_2000_DPS);
    lsm.setAccelDataRate(LSM6DS_RATE_104_HZ);
    lsm.setGyroDataRate(LSM6DS_RATE_104_HZ);
    imuOk = true;
    Serial.println("[FC] LSM6DSOX OK");
  } else if (lsm.initFault) {
    Serial.println("[FC] LSM6DSOX identified but reset/config failed; START inhibited");
  } else {
    Serial.println("[FC] WARN LSM6DSOX not found");
  }
  Serial1.begin(GPS_BAUD);
}

static void updateSensors(uint32_t now) {
  while (Serial1.available()) gps.encode((char)Serial1.read());

  if (imuOk) {
    sensors_event_t acc, gyr, tmp;
    lsm.getEvent(&acc, &gyr, &tmp);
    float ax = acc.acceleration.x, ay = acc.acceleration.y, az = acc.acceleration.z;
    float gx = gyr.gyro.x - gyroBias[0];
    float gy = gyr.gyro.y - gyroBias[1];
    float gz = gyr.gyro.z - gyroBias[2];
    anet = sqrtf(ax * ax + ay * ay + az * az);

    if (state == ST_CALIBRATING) {
      calGyroSum[0] += gyr.gyro.x;
      calGyroSum[1] += gyr.gyro.y;
      calGyroSum[2] += gyr.gyro.z;
      calGyroSamples++;
    }

    if (state == ST_BOOST || state == ST_COAST) {
      updateImuEstimation(now, ax, ay, az, gx, gy, gz);
    } else {
      // pad/descent: attitude from accel (valid near 1 g), yaw from gyro
      roll = atan2f(ay, az) * RAD_TO_DEG;
      pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
      float dt = lastAttMs ? (now - lastAttMs) / 1000.0f : 0.0f;
      if (dt > 0.0f && dt < 0.5f) {
        yaw += gz * RAD_TO_DEG * dt;
        if (yaw > 180.0f) yaw -= 360.0f;
        else if (yaw < -180.0f) yaw += 360.0f;
      }
      lastAttMs = now;
    }
  }

  if (bmpOk && bmp.performReading()) {
    pressurePa = bmp.pressure;          // Pa
    temperatureC = bmp.temperature;     // C
    float baroAltRaw = bmp.readAltitude(groundPressureHpa);
    if (state == ST_CALIBRATING) {
      calPressureSum += pressurePa;
      calSamples++;
    }
    bool imuSource = (state == ST_BOOST) || (state == ST_COAST && !baroRearmed);
    if (!imuSource) {
      if (!baroRearmed) {
        // first baro sample after the IMU phase: pin to the IMU estimate (no step)
        baroOffset = relAlt - baroAltRaw;
        baroRearmed = true;
        Serial.print("[FC] baro re-armed, offset="); Serial.println(baroOffset);
      }
      float newAlt = baroAltRaw + baroOffset;
      if (haveAltSample && lastAltSampleMs) {
        float dt = (now - lastAltSampleMs) / 1000.0f;
        if (dt > 0.0f) {
          float raw = (newAlt - relAlt) / dt;
          vel = (vel * 0.7f) + (raw * 0.3f);
        }
      }
      relAlt = newAlt;
      haveAltSample = true;
      lastAltSampleMs = now;
    }
  }
}

// ---------------- Flight state updates ----------------
static void updateState(uint32_t now) {
  if (state == ST_CALIBRATING &&
      (uint32_t)(now - stateEnteredMs) >= CALIBRATION_MS) {
    if (calSamples > 0) {
      groundPressureHpa = (float)(calPressureSum / (double)calSamples / 100.0);
      Serial.print("[FC] ground pressure set: "); Serial.println(groundPressureHpa);
    }
    if (calGyroSamples > 0) {
      gyroBias[0] = (float)(calGyroSum[0] / (double)calGyroSamples);
      gyroBias[1] = (float)(calGyroSum[1] / (double)calGyroSamples);
      gyroBias[2] = (float)(calGyroSum[2] / (double)calGyroSamples);
      Serial.print("[FC] gyro bias set: ");
      Serial.print(gyroBias[0]); Serial.print(" ");
      Serial.print(gyroBias[1]); Serial.print(" ");
      Serial.println(gyroBias[2]);
    }
    relAlt = 0.0f;
    vel = 0.0f;
    baroOffset = 0.0f;
    baroRearmed = true;
    haveAltSample = false;
    setState(ST_INIT);
  }

  if (state == ST_ARMED) {
    if (cfg.armed_idle_timeout_ms > 0 &&
        (uint32_t)(now - armedAtMs) >= cfg.armed_idle_timeout_ms) {
      setState(ST_INIT);  // auto-disarm; Bluetooth may re-arm from INIT
      return;
    }
    if ((uint32_t)(now - armedAtMs) >= cfg.min_time_after_arm_ms) {
      bool cond = (relAlt >= cfg.launch_alt_gain_m) || (anet >= cfg.launch_anet_thresh);
      if (cond) {
        if (!launchCandMs) launchCandMs = now;
        else if ((uint32_t)(now - launchCandMs) >= cfg.launch_confirm_ms) {
          launchMs = now;
          vel = 0.0f;
          relAlt = 0.0f;
          fltRoll = roll * DEG_TO_RAD;
          fltPitch = pitch * DEG_TO_RAD;
          fltYaw = yaw * DEG_TO_RAD;
          lastImuMs = 0;
          baroRearmed = false;
          baroOffset = 0.0f;
          haveAltSample = false;
          coastCandMs = 0;
          apogeeCandMs = 0;
          groundCandMs = 0;
          Serial.println("[FC] LAUNCH detected");
          setState(ST_BOOST);
        }
      } else {
        launchCandMs = 0;
      }
    }
  }

  if (state == ST_BOOST) {
    if (fabsf(anet - GRAVITY_MPS2) < BOOST_END_ACCEL_TOL) {
      if (!coastCandMs) coastCandMs = now;
      else if ((uint32_t)(now - coastCandMs) >= BOOST_END_CONFIRM_MS) setState(ST_COAST);
    } else {
      coastCandMs = 0;
    }
  }

  if (state == ST_COAST) {
    // slow enough that baro is trustworthy again (subsonic): re-arm it;
    // the next baro sample pins its offset to the IMU estimate (no step)
    if (!baroRearmed && fabsf(vel) < BARO_REARM_MPS) baroRearmed = true;
    if (vel < cfg.apogee_vneg_thresh) {
      if (!apogeeCandMs) apogeeCandMs = now;
      else if ((uint32_t)(now - apogeeCandMs) >= cfg.apogee_confirm_ms) setState(ST_APOGEE);
    } else {
      apogeeCandMs = 0;
    }
  }

  if (state == ST_APOGEE &&
      (uint32_t)(now - launchMs) >= cfg.drogue_min_ms) {
    firePyro(0, cfg.pyro_pulse_ms);  // DROGUE
    drogueFiredMs = now;
    setState(ST_DEPLOY_DROGUE);
  }

  if (state == ST_DEPLOY_DROGUE && pyros[0].offAtMs == 0) {
    setState(ST_DROGUE_DESCENT);
  }

  if (state == ST_DROGUE_DESCENT) {
    bool mainDue = false;
    // drogue-failed: baro descent rate above threshold, only after the baro
    // transient right after drogue fire has settled
    if ((uint32_t)(now - drogueFiredMs) >= cfg.drogue_min_ms &&
        vel < -cfg.drogue_overspeed_mps) {
      Serial.println("[FC] drogue overspeed; deploying main");
      mainDue = true;
    }
    if (relAlt <= cfg.main_deploy_alt_m &&
        (uint32_t)(now - launchMs) >= cfg.main_min_ms) {
      mainDue = true;
    }
    if (mainDue) {
      firePyro(1, cfg.pyro_pulse_ms);  // MAIN
      setState(ST_DEPLOY_MAIN);
    }
  }

  if (state == ST_DEPLOY_MAIN && pyros[1].offAtMs == 0) {
    setState(ST_MAIN_DESCENT);
  }

  if (state == ST_MAIN_DESCENT) {
    if (fabsf(relAlt) <= cfg.ground_alt_near_m) {
      if (!groundCandMs) groundCandMs = now;
      else if ((uint32_t)(now - groundCandMs) >= cfg.ground_alt_hold_ms) setState(ST_FINISHED);
    } else {
      groundCandMs = 0;
    }
  }

  // Time bailouts (times relative to T0); only fire if that pyro hasn't fired.
  if (state >= ST_BOOST && state <= ST_APOGEE &&
      (uint32_t)(now - launchMs) >= cfg.drogue_max_ms) {
    Serial.println("[FC] BAILOUT drogue_max_ms; firing drogue");
    firePyro(0, cfg.pyro_pulse_ms);
    drogueFiredMs = now;
    setState(ST_DEPLOY_DROGUE);
  }
  if (state >= ST_BOOST && state <= ST_DROGUE_DESCENT &&
      (uint32_t)(now - launchMs) >= cfg.main_max_ms) {
    Serial.println("[FC] BAILOUT main_max_ms; firing main");
    firePyro(1, cfg.pyro_pulse_ms);
    setState(ST_DEPLOY_MAIN);
  }
}

// ---------------- LED ----------------
static void updateLed(uint32_t now) {
  switch (state) {
    case ST_ARMED: digitalWrite(LED_PIN, HIGH); break;
    case ST_CALIBRATING: digitalWrite(LED_PIN, (now % 125) < 62); break;
    case ST_INIT: digitalWrite(LED_PIN, (now % 500) < 100); break;
    case ST_BOOST:
    case ST_COAST:
    case ST_APOGEE:
    case ST_DEPLOY_DROGUE:
    case ST_DROGUE_DESCENT:
    case ST_DEPLOY_MAIN:
    case ST_MAIN_DESCENT:
    case ST_FINISHED:
      digitalWrite(LED_PIN, (now % 250) < 40);  // flight: short blink
      break;
    default: digitalWrite(LED_PIN, (now % 1000) < 500); break;
  }
}

// RadioHead completes TX in its interrupt handler. Never wait for airtime
// (or a missing TxDone interrupt) in the sensor and state-machine loop.
static void radioCycle(uint32_t now) {
  if (!radioOk) return;
  if (radio.mode() == RHGenericDriver::RHModeTx) {
    if (now - lastTxMs < TX_TIMEOUT_MS) return;
    radio.setModeIdle();
  }
  uint8_t packet[PACKET_SIZE];
  buildPacket(packet);
  if (radio.send(packet, sizeof(packet))) lastTxMs = now;
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  pinMode(PIN_MAIN, OUTPUT);
  pinMode(PIN_DROGUE, OUTPUT);
  pinMode(PIN_AIRSTART, OUTPUT);
  digitalWrite(PIN_MAIN, LOW);
  digitalWrite(PIN_DROGUE, LOW);
  digitalWrite(PIN_AIRSTART, LOW);

  Serial.begin(115200);
  uint32_t started = millis();
  while (!Serial && (millis() - started < 1500)) delay(10);

  Serial.println("[FC] RocketComputer starting");
  loadConfig();
  Serial2.setTX(BT_TX);
  Serial2.setRX(BT_RX);
  Serial2.setFIFOSize(256);
  Serial2.begin(BT_BAUD);
  Serial.print("[BT] UART1 started, GP24 TX / GP25 RX, baud=");
  Serial.println(BT_BAUD);
  initSensors();

  Serial.println("[FC] Starting LoRa");
  reset_radio();
  radioOk = radio.init() && radio.setFrequency(RADIO_MHZ);
  if (radioOk) {
    radio.setTxPower(10, false);
    radio.setModeIdle();
    Serial.println("[FC] LoRa telemetry ready at 915 MHz");
  } else {
    Serial.println("[FC] LoRa unavailable; flight loop and Bluetooth remain active");
  }

  stateEnteredMs = millis();
  nextCycleMs = millis();
  // Discard transitions caused by selecting the UART function at boot.
  takeFallingEdge(BT_RX);
  takeFallingEdge(BT_TX);
  Serial.println("[BT] Setup complete; entering flight loop");
}

void loop() {
  pollControl();
  uint32_t now = millis();
  pollBtDiagnostics(now);
  updateSensors(now);
  updateState(now);
  updatePyros(now);
  updateLed(now);

  if ((int32_t)(now - nextCycleMs) >= 0) {
    nextCycleMs = now + ((state >= ST_ARMED) ? FLIGHT_CYCLE_MS : CYCLE_MS);
    radioCycle(now);
  }
  delay(2);
}
