/**
 * @file Firmware_BMS_BRONE.ino
 * @brief Firmware BMS Hardware untuk Board Robot BRONE V2 (Rev 1.1)
 * @target ESP32-S3 SuperMini / ESP32-S3-Zero (Arduino-ESP32 Core)
 *
 * ============================================================================
 * PENGATURAN ARDUINO IDE (ESP32-S3 SuperMini / ESP32-S3-Zero):
 *   - Board              : ESP32S3 Dev Module
 *   - USB CDC On Boot    : Enabled  <-- WAJIB agar console Monitor USB terbaca!
 *   - CPU Frequency      : 240 MHz (WiFi)
 *   - Flash Size         : 4MB (32Mb)
 *   - Upload Speed       : 921600
 *   - Library Eksternal  : TIDAK PERLU (Driver INA3221 & DS18B20 built-in)
 * ============================================================================
 *
 * RINGKASAN HARDWARE (Board_Robot_V2.kicad_sch):
 *   - INA3221 (I2C: SDA=GPIO8, SCL=GPIO9, PV=GPIO4):
 *       * Shunt bawaan 100 mOhm (R100) || R01 (10 mOhm) = 9.0909 mOhm
 *       * Rentang arus maks: +/- 18.018 A (resolusi ~4.4 mA/LSB)
 *       * CH1: NUC_power_4S       -> Intel NUC (4S LiPo / Adapter, Fuse F1 12A)
 *       * CH2: MCU_servo_power_3S -> Jetson (F2 8A) + OpenCR (F3 8A) (3S LiPo)
 *       * CH3: MCU_servo_power_3S -> Servo XM530 (Fuse F4 15A) (3S LiPo)
 *   - Kontrol Load Switch (Active HIGH via J13..J16):
 *       * GPIO2 -> Sgn_Mk_NUC
 *       * GPIO3 -> Sgn_Mk_Jetson
 *       * GPIO5 -> Sgn_Mk_OpenCR
 *       * GPIO6 -> Sgn_Mk_Servo
 *   - Sensor Suhu 2x DS18B20 (U3, U4): GPIO7 (1_wire)
 *   - Buzzer (BZ1)                   : GPIO1
 *   - RS-485 MAX485 (U6)             : TX/DI=GPIO10, RX/RO=GPIO11, DE_RE=GPIO12
 */

#include "native_platform.h"
#include <math.h>
#include <string.h>

#include "config.h"
#include "ina3221_driver.h"
#include "ds18b20_driver.h"
#include "brone_ap.h"

// ============================================================================
// BITMASK FAULT & WARNING
// ============================================================================
enum FaultFlags : uint32_t {
  FAULT_NONE          = 0,
  FAULT_CH1_OCP       = (1UL << 0),  // Over-Current NUC (CH1)
  FAULT_CH1_UVP       = (1UL << 1),  // Hard Under-Voltage 4S (CH1)
  FAULT_CH1_OVP       = (1UL << 2),  // Over-Voltage 4S (CH1)
  FAULT_CH2_OCP       = (1UL << 3),  // Over-Current MCU: Jetson+OpenCR (CH2)
  FAULT_CH3_OCP       = (1UL << 4),  // Over-Current Servo (CH3)
  FAULT_3S_UVP        = (1UL << 5),  // Hard Under-Voltage 3S (CH2/CH3)
  FAULT_3S_OVP        = (1UL << 6),  // Over-Voltage 3S (CH2/CH3)
  FAULT_OTP           = (1UL << 7),  // Over-Temperature (DS18B20 U3/U4)
  FAULT_INA_COMM      = (1UL << 8),  // Komunikasi I2C INA3221 gagal
  FAULT_4S_DOD92      = (1UL << 9),  // Li-ion 4S mencapai DoD >= 92% -> Paksa matikan Sgn_Mk_NUC
  FAULT_3S_DOD92      = (1UL << 10), // LiPo 3S mencapai DoD >= 92%   -> Paksa matikan Sgn_Mk_Jetson/OpenCR/Servo
  FAULT_CH1_PRE_SHORT = (1UL << 11), // Terdeteksi arus/short di CH1 saat MOSFET OFF (pre-start)
  FAULT_CH2_PRE_SHORT = (1UL << 12), // Terdeteksi arus/short di CH2 saat MOSFET OFF (pre-start)
  FAULT_CH3_PRE_SHORT = (1UL << 13)  // Terdeteksi arus/short di CH3 saat MOSFET OFF (pre-start)
};

enum WarnFlags : uint32_t {
  WARN_NONE       = 0,
  WARN_4S_DOD75   = (1UL << 0),  // Li-ion 4S DoD >= 75% (2x beep / 2 detik)
  WARN_4S_DOD85   = (1UL << 1),  // Li-ion 4S DoD >= 85% (2x beep / 0.5 detik)
  WARN_3S_DOD75   = (1UL << 2),  // LiPo 3S DoD >= 75%   (1x beep / 2 detik)
  WARN_3S_DOD85   = (1UL << 3),  // LiPo 3S DoD >= 85%   (1x beep / 0.5 detik)
  WARN_CH1_CURR   = (1UL << 4),
  WARN_CH2_CURR   = (1UL << 5),
  WARN_CH3_CURR   = (1UL << 6),
  WARN_TEMP       = (1UL << 7),
  WARN_INA_PV_LOW = (1UL << 8)
};

enum OutputMode : uint8_t {
  OUTPUT_TABLE = 0,
  OUTPUT_JSON  = 1
};

// Forward declarations untuk fungsi yang dipanggil di fase pre-start
std::string buildFaultString(uint32_t f);
std::string buildJsonTelemetry();

// ============================================================================
// SUBSISTEM BUZZER NON-BLOCKING (GPIO1) - POLA DoD & DERING NOKIA
// ============================================================================
class BuzzerController {
public:
  enum Pattern : uint8_t {
    PAT_SILENT = 0,
    PAT_4S_DOD75,   // Li-ion 4S DoD 75%: Beep 2x setiap 2 detik
    PAT_4S_DOD85,   // Li-ion 4S DoD 85%: Beep 2x setiap 0.5 detik
    PAT_3S_DOD75,   // LiPo 3S DoD 75%  : Beep 1x setiap 2 detik
    PAT_3S_DOD85,   // LiPo 3S DoD 85%  : Beep 1x setiap 0.5 detik
    PAT_NOKIA,      // DoD 92% (4S/3S)  : Dering Nokia (Gran Vals)
    PAT_WARN,       // Peringatan umum (arus/suhu/PV)
    PAT_FAULT       // Fault kritis lain (OCP/OVP/OTP/I2C)
  };

  struct ToneStep {
    uint16_t freqHz;      // 0 = diam, >0 = frekuensi (Hz) untuk passive / HIGH untuk active
    uint16_t durationMs;  // Durasi step (ms)
  };

  explicit BuzzerController(uint8_t pin) : _pin(pin) {}

  void begin() {
    pinMode(_pin, OUTPUT);
    setHardware(0);
  }

  void setMuted(bool muted) {
    _muted = muted;
    if (_muted) {
      setHardware(0);
    } else {
      restartCurrentPattern();
    }
  }

  bool isMuted() const { return _muted; }

  void setPassiveMode(bool passive) {
    if (_passive != passive) {
      setHardware(0);
      _passive = passive;
      restartCurrentPattern();
    }
  }

  bool isPassiveMode() const { return _passive; }

  // Beep singkat (hanya digunakan saat boot / konfirmasi perintah)
  void chirp(uint8_t count = 1, uint16_t onMs = 60, uint16_t offMs = 60) {
    if (_muted) return;
    for (uint8_t i = 0; i < count; i++) {
      setHardware(BUZZER_PASSIVE_FREQ_HZ);
      delay(onMs);
      setHardware(0);
      if (i + 1 < count) delay(offMs);
    }
  }

  void setPattern(Pattern pat) {
    if (_pattern != pat) {
      _pattern = pat;
      restartCurrentPattern();
    }
  }

  Pattern getPattern() const { return _pattern; }

  void update() {
    if (_muted || _pattern == PAT_SILENT) {
      if (_currentFreq != 0) {
        setHardware(0);
      }
      return;
    }

    // Setelah dering Nokia selesai 1x pada PAT_NOKIA, buzzer menyala panjang terus-menerus
    if (_pattern == PAT_NOKIA && _nokiaLongHold) {
      if (_currentFreq != BUZZER_PASSIVE_FREQ_HZ) {
        setHardware(BUZZER_PASSIVE_FREQ_HZ);
      }
      return;
    }

    const ToneStep *seq = nullptr;
    uint8_t len = 0;
    getSequence(_pattern, seq, len);
    if (!seq || len == 0) {
      setHardware(0);
      return;
    }

    uint32_t now = millis();
    if (!_stepActive) {
      _stepIdx = 0;
      _stepStartMs = now;
      _stepActive = true;
      setHardware(seq[0].freqHz);
      return;
    }

    if ((now - _stepStartMs) >= seq[_stepIdx].durationMs) {
      if (_pattern == PAT_NOKIA && (_stepIdx + 1) >= len) {
        // Dering Nokia selesai 1 kali -> masuk mode menyala panjang (continuous beep)
        _nokiaLongHold = true;
        setHardware(BUZZER_PASSIVE_FREQ_HZ);
        return;
      }
      _stepIdx = (_stepIdx + 1) % len;
      _stepStartMs = now;
      setHardware(seq[_stepIdx].freqHz);
    }
  }

private:
  uint8_t  _pin;
  bool     _muted         = false;
  bool     _passive       = BUZZER_IS_PASSIVE;
  bool     _stepActive    = false;
  bool     _nokiaLongHold = false;
  uint16_t _currentFreq   = 0;
  uint8_t  _stepIdx       = 0;
  Pattern  _pattern       = PAT_SILENT;
  uint32_t _stepStartMs   = 0;

  void restartCurrentPattern() {
    _stepIdx = 0;
    _stepActive = false;
    _nokiaLongHold = false;
    setHardware(0);
  }

  void setHardware(uint16_t freqHz) {
    _currentFreq = freqHz;
    if (_passive) {
      if (freqHz > 0) {
        tone(_pin, freqHz);
      } else {
        noTone(_pin);
        digitalWrite(_pin, LOW);
      }
    } else {
      noTone(_pin);
      digitalWrite(_pin, (freqHz > 0) ? HIGH : LOW);
    }
  }

  void getSequence(Pattern pat, const ToneStep *&seq, uint8_t &len) const {
    // 4S Li-ion DoD 75%: Beep 2x setiap 2.0 detik (80+80+80+1760 = 2000 ms)
    static constexpr ToneStep SEQ_4S_DOD75[] = {
      {2700, 80}, {0, 80}, {2700, 80}, {0, 1760}
    };

    // 4S Li-ion DoD 85%: Beep 2x setiap 0.5 detik (70+60+70+300 = 500 ms)
    static constexpr ToneStep SEQ_4S_DOD85[] = {
      {3100, 70}, {0, 60}, {3100, 70}, {0, 300}
    };

    // 3S LiPo DoD 75%: Beep 1x setiap 2.0 detik (120+1880 = 2000 ms)
    static constexpr ToneStep SEQ_3S_DOD75[] = {
      {2200, 120}, {0, 1880}
    };

    // 3S LiPo DoD 85%: Beep 1x setiap 0.5 detik (100+400 = 500 ms)
    static constexpr ToneStep SEQ_3S_DOD85[] = {
      {2500, 100}, {0, 400}
    };

    // Dering Nokia asli (Gran Vals) 1 kali, jeda singkat 180 ms lalu menyala panjang
    static constexpr ToneStep SEQ_NOKIA_MELODY[] = {
      {1319, 125}, {0, 20},  // E6
      {1175, 125}, {0, 20},  // D6
      {740,  250}, {0, 25},  // F#5
      {831,  250}, {0, 25},  // G#5
      {1109, 125}, {0, 20},  // C#6
      {988,  125}, {0, 20},  // B5
      {587,  250}, {0, 25},  // D5
      {659,  250}, {0, 25},  // E5
      {988,  125}, {0, 20},  // B5
      {880,  125}, {0, 20},  // A5
      {554,  250}, {0, 25},  // C#5
      {659,  250}, {0, 25},  // E5
      {880,  500}, {0, 180}  // A5 + jeda singkat sebelum bunyi panjang
    };

    // Irama Nokia klasik 1 kali untuk Active Buzzer (... -- ...), jeda 180 ms lalu menyala panjang
    static constexpr ToneStep SEQ_NOKIA_ACTIVE[] = {
      {2700, 80},  {0, 70},
      {2700, 80},  {0, 70},
      {2700, 80},  {0, 160},
      {2700, 220}, {0, 90},
      {2700, 220}, {0, 160},
      {2700, 80},  {0, 70},
      {2700, 80},  {0, 70},
      {2700, 80},  {0, 180}
    };

    // Peringatan umum (arus / suhu / PV)
    static constexpr ToneStep SEQ_WARN[] = {
      {2000, 120}, {0, 2380}
    };

    // Fault kritis non-DoD (OCP / OVP / OTP / I2C)
    static constexpr ToneStep SEQ_FAULT[] = {
      {3400, 200}, {0, 200}
    };

    switch (pat) {
      case PAT_4S_DOD75:
        seq = SEQ_4S_DOD75;
        len = sizeof(SEQ_4S_DOD75) / sizeof(SEQ_4S_DOD75[0]);
        break;
      case PAT_4S_DOD85:
        seq = SEQ_4S_DOD85;
        len = sizeof(SEQ_4S_DOD85) / sizeof(SEQ_4S_DOD85[0]);
        break;
      case PAT_3S_DOD75:
        seq = SEQ_3S_DOD75;
        len = sizeof(SEQ_3S_DOD75) / sizeof(SEQ_3S_DOD75[0]);
        break;
      case PAT_3S_DOD85:
        seq = SEQ_3S_DOD85;
        len = sizeof(SEQ_3S_DOD85) / sizeof(SEQ_3S_DOD85[0]);
        break;
      case PAT_NOKIA:
        if (_passive) {
          seq = SEQ_NOKIA_MELODY;
          len = sizeof(SEQ_NOKIA_MELODY) / sizeof(SEQ_NOKIA_MELODY[0]);
        } else {
          seq = SEQ_NOKIA_ACTIVE;
          len = sizeof(SEQ_NOKIA_ACTIVE) / sizeof(SEQ_NOKIA_ACTIVE[0]);
        }
        break;
      case PAT_WARN:
        seq = SEQ_WARN;
        len = sizeof(SEQ_WARN) / sizeof(SEQ_WARN[0]);
        break;
      case PAT_FAULT:
        seq = SEQ_FAULT;
        len = sizeof(SEQ_FAULT) / sizeof(SEQ_FAULT[0]);
        break;
      default:
        seq = nullptr;
        len = 0;
        break;
    }
  }
};

// ============================================================================
// OBJEK DRIVER & STATUS GLOBAL BMS
// ============================================================================
INA3221Driver    ina3221;
DS18B20Bus       tempBus(PIN_ONEWIRE);
BuzzerController buzzer(PIN_BUZZER);
ConfigStore      prefs;
RuntimeConfig    cfg;

INA3221Driver::ChannelData chData[3];
float chEnergyWh[3]  = {0.0f, 0.0f, 0.0f};
float chChargeMah[3] = {0.0f, 0.0f, 0.0f};

// Status saklar beban: desired (permintaan user/boot) vs actual (output GPIO)
struct LoadStates {
  bool nuc    = false;
  bool jetson = false;
  bool opencr = false;
  bool servo  = false;
};

LoadStates desiredLoads;
LoadStates actualLoads;

// Status proteksi & sistem
bool       protectionEnabled   = BMS_AUTO_PROTECTION_DEFAULT;
bool       streamEnabled       = true;
bool       rs485AutoTelemetry  = RS485_AUTO_TELEMETRY_DEFAULT;
OutputMode outputMode          = OUTPUT_TABLE;

uint32_t   activeFaults        = FAULT_NONE;
uint32_t   activeWarnings      = WARN_NONE;
bool       inaPvHigh           = false;
uint16_t   inaMaskEnableReg    = 0;

// Status sistem, sumber daya & pre-start safety check
SystemState     systemState        = SYS_PRE_START;
uint32_t        preStartBeginMs    = 0;
uint8_t         preStartLastSec    = 0xFF;

PowerSourceType source4s           = SRC_OFFLINE;
PowerSourceType source3s           = SRC_OFFLINE;

// Timer debounce proteksi (0 = kondisi belum aktif)
uint32_t tPreShortStart[3] = {0, 0, 0};
uint32_t tOcpStart[3]      = {0, 0, 0};
uint32_t tUvp4sStart       = 0;
uint32_t tOvp4sStart       = 0;
uint32_t tUvp3sStart       = 0;
uint32_t tOvp3sStart       = 0;
uint32_t tDod4s92Start     = 0;
uint32_t tDod3s92Start     = 0;
uint32_t tOtpStart         = 0;

// Deteksi cabut baterai setelah DoD 92% -> matikan buzzer -> tunggu pasang ulang -> reload sistem
bool     waitReconnect4s   = false;
bool     waitReconnect3s   = false;
uint32_t tUnplug4sStart    = 0;
uint32_t tUnplug3sStart    = 0;
uint32_t tReconnect4sStart = 0;
uint32_t tReconnect3sStart = 0;

// Level DoD aktif (0 = normal, 1 = >=75%, 2 = >=85%, 3 = >=92%) dengan histeresis
uint8_t  dodStage4s     = 0;
uint8_t  dodStage3s     = 0;
float    lastDod4sPct   = 0.0f;
float    lastDod3sPct   = 0.0f;

// Mode tes buzzer manual dari console CLI (PAT_SILENT = tidak aktif / mode normal BMS)
bool                      buzzerTestActive  = false;
BuzzerController::Pattern buzzerTestPattern = BuzzerController::PAT_SILENT;

// Timer scheduler non-blocking
uint32_t lastSampleMs    = 0;
uint32_t lastTelemetryMs = 0;
uint8_t  i2cErrorCount   = 0;

// Buffer perintah console CLI
char   cmdBuf[96];
size_t cmdLen = 0;

// ============================================================================
// ESTIMASI SoC & DoD BATERAI Li-ion 4S & LiPo 3S (PIECEWISE LINEAR OCV)
// ============================================================================
float interpolateTable(float x, const float *xTab, const float *yTab, uint8_t n) {
  if (x <= xTab[0])     return yTab[0];
  if (x >= xTab[n - 1]) return yTab[n - 1];
  for (uint8_t i = 0; i < n - 1; i++) {
    if (x <= xTab[i + 1]) {
      float frac = (x - xTab[i]) / (xTab[i + 1] - xTab[i]);
      return yTab[i] + frac * (yTab[i + 1] - yTab[i]);
    }
  }
  return yTab[n - 1];
}

// Kurva OCV sel Li-ion (4S pack untuk NUC: 3.00V=0% .. 4.20V=100%)
//   DoD 75% (SoC 25%) ~= 3.50 V/sel (14.00 V)
//   DoD 85% (SoC 15%) ~= 3.38 V/sel (13.52 V)
//   DoD 92% (SoC  8%) ~= 3.26 V/sel (13.04 V)
float estimateLiIonCellSoc(float cellV) {
  static constexpr uint8_t N = 13;
  static constexpr float vTable[N] = {
    3.00f, 3.20f, 3.26f, 3.30f, 3.38f, 3.45f, 3.50f, 3.54f, 3.61f, 3.68f, 3.85f, 4.06f, 4.20f
  };
  static constexpr float socTable[N] = {
    0.0f,  5.0f,  8.0f, 10.0f, 15.0f, 20.0f, 25.0f, 30.0f, 40.0f, 50.0f, 70.0f, 90.0f, 100.0f
  };
  return interpolateTable(cellV, vTable, socTable, N);
}

// Kurva OCV sel LiPo (3S pack untuk MCU & Servo: 3.20V=0% .. 4.20V=100%)
//   DoD 75% (SoC 25%) ~= 3.72 V/sel (11.16 V)
//   DoD 85% (SoC 15%) ~= 3.64 V/sel (10.92 V)
//   DoD 92% (SoC  8%) ~= 3.52 V/sel (10.56 V)
float estimateLipoCellSoc(float cellV) {
  static constexpr uint8_t N = 13;
  static constexpr float vTable[N] = {
    3.20f, 3.45f, 3.52f, 3.58f, 3.64f, 3.69f, 3.72f, 3.75f, 3.79f, 3.83f, 3.95f, 4.11f, 4.20f
  };
  static constexpr float socTable[N] = {
    0.0f,  5.0f,  8.0f, 10.0f, 15.0f, 20.0f, 25.0f, 30.0f, 40.0f, 50.0f, 70.0f, 90.0f, 100.0f
  };
  return interpolateTable(cellV, vTable, socTable, N);
}

PowerSourceType classify4sSource(float packV) {
  if (packV < RAIL_PRESENT_MIN_V) return SRC_OFFLINE;
  if (packV >= cfg.psu4sMinV)     return SRC_PSU;      // Power Supply ~19V
  return SRC_BATTERY;                                  // Baterai Li-ion 4S
}

PowerSourceType classify3sSource(float packV) {
  if (packV < RAIL_PRESENT_MIN_V) return SRC_OFFLINE;
  if (packV >= cfg.psu3sMinV)     return SRC_PSU;      // Power Supply ~15V
  return SRC_BATTERY;                                  // Baterai LiPo 3S
}

void applyRuntimeConfigToHardware() {
  protectionEnabled  = cfg.protectionEnabled;
  rs485AutoTelemetry = cfg.rs485AutoTelemetry;
  buzzer.setPassiveMode(cfg.buzzerPassive);
  buzzer.setMuted(cfg.buzzerMuted);

  if (ina3221.isConnected()) {
    ina3221.setCalibration(CH_NUC_4S,   cfg.iGainCh1, ina3221.getCurrentOffset(CH_NUC_4S));
    ina3221.setCalibration(CH_MCU_3S,   cfg.iGainCh2, ina3221.getCurrentOffset(CH_MCU_3S));
    ina3221.setCalibration(CH_SERVO_3S, cfg.iGainCh3, ina3221.getCurrentOffset(CH_SERVO_3S));

    ina3221.setVoltageCalibration(CH_NUC_4S,   CH1_VOLTAGE_GAIN, cfg.vOffCh1);
    ina3221.setVoltageCalibration(CH_MCU_3S,   CH2_VOLTAGE_GAIN, cfg.vOffCh2);
    ina3221.setVoltageCalibration(CH_SERVO_3S, CH3_VOLTAGE_GAIN, cfg.vOffCh3);

    ina3221.setCurrentLimits(CH_NUC_4S,   NUC_WARN_CURRENT_A,   cfg.ocpNucA);
    ina3221.setCurrentLimits(CH_MCU_3S,   MCU_WARN_CURRENT_A,   cfg.ocpMcuA);
    ina3221.setCurrentLimits(CH_SERVO_3S, SERVO_WARN_CURRENT_A, cfg.ocpSrvA);
    ina3221.setPowerValidLimits(INA_PV_LOWER_LIMIT_V - cfg.vOffCh2,
                                INA_PV_UPPER_LIMIT_V - cfg.vOffCh2);
  }
}

void saveConfigToNvs() {
  if (!prefs.begin("bms_brone", false)) return;
  prefs.putUChar("ctrl", static_cast<uint8_t>(cfg.controlMode));
  prefs.putBool("prot", cfg.protectionEnabled);
  prefs.putBool("bpas", cfg.buzzerPassive);
  prefs.putBool("bmut", cfg.buzzerMuted);
  prefs.putBool("r485", cfg.rs485AutoTelemetry);
  prefs.putULong("pms", cfg.preStartMs);
  prefs.putFloat("pshr", cfg.preShortA);
  prefs.putFloat("dod1", cfg.dodWarn1);
  prefs.putFloat("dod2", cfg.dodWarn2);
  prefs.putFloat("dodc", cfg.dodCutoff);
  prefs.putFloat("ocp1", cfg.ocpNucA);
  prefs.putFloat("ocp2", cfg.ocpMcuA);
  prefs.putFloat("ocp3", cfg.ocpSrvA);
  prefs.putFloat("ovp4", cfg.ovp4sV);
  prefs.putFloat("ovp3", cfg.ovp3sV);
  prefs.putFloat("psu4", cfg.psu4sMinV);
  prefs.putFloat("psu3", cfg.psu3sMinV);
  prefs.putFloat("twrn", cfg.tempWarnC);
  prefs.putFloat("tcut", cfg.tempCutoffC);
  prefs.putFloat("vof1", cfg.vOffCh1);
  prefs.putFloat("vof2", cfg.vOffCh2);
  prefs.putFloat("vof3", cfg.vOffCh3);
  prefs.putFloat("ign1", cfg.iGainCh1);
  prefs.putFloat("ign2", cfg.iGainCh2);
  prefs.putFloat("ign3", cfg.iGainCh3);
  prefs.putBool("saved", true);
  prefs.commit();
  prefs.end();
}

void loadConfigFromNvs() {
  cfg.setFactoryDefaults();
  if (!prefs.begin("bms_brone", true)) return;
  if (prefs.getBool("saved", false)) {
    cfg.controlMode        = static_cast<BmsControlMode>(prefs.getUChar("ctrl", CTRL_DEFAULT));
    cfg.protectionEnabled  = prefs.getBool("prot", cfg.protectionEnabled);
    cfg.buzzerPassive      = prefs.getBool("bpas", cfg.buzzerPassive);
    cfg.buzzerMuted        = prefs.getBool("bmut", cfg.buzzerMuted);
    cfg.rs485AutoTelemetry = prefs.getBool("r485", cfg.rs485AutoTelemetry);
    cfg.preStartMs         = prefs.getULong("pms", cfg.preStartMs);
    cfg.preShortA          = prefs.getFloat("pshr", cfg.preShortA);
    cfg.dodWarn1           = prefs.getFloat("dod1", cfg.dodWarn1);
    cfg.dodWarn2           = prefs.getFloat("dod2", cfg.dodWarn2);
    cfg.dodCutoff          = prefs.getFloat("dodc", cfg.dodCutoff);
    cfg.ocpNucA            = prefs.getFloat("ocp1", cfg.ocpNucA);
    cfg.ocpMcuA            = prefs.getFloat("ocp2", cfg.ocpMcuA);
    cfg.ocpSrvA            = prefs.getFloat("ocp3", cfg.ocpSrvA);
    cfg.ovp4sV             = prefs.getFloat("ovp4", cfg.ovp4sV);
    cfg.ovp3sV             = prefs.getFloat("ovp3", cfg.ovp3sV);
    cfg.psu4sMinV          = prefs.getFloat("psu4", cfg.psu4sMinV);
    cfg.psu3sMinV          = prefs.getFloat("psu3", cfg.psu3sMinV);
    cfg.tempWarnC          = prefs.getFloat("twrn", cfg.tempWarnC);
    cfg.tempCutoffC        = prefs.getFloat("tcut", cfg.tempCutoffC);
    cfg.vOffCh1            = prefs.getFloat("vof1", cfg.vOffCh1);
    cfg.vOffCh2            = prefs.getFloat("vof2", cfg.vOffCh2);
    cfg.vOffCh3            = prefs.getFloat("vof3", cfg.vOffCh3);
    cfg.iGainCh1           = prefs.getFloat("ign1", cfg.iGainCh1);
    cfg.iGainCh2           = prefs.getFloat("ign2", cfg.iGainCh2);
    cfg.iGainCh3           = prefs.getFloat("ign3", cfg.iGainCh3);
  }
  prefs.end();
}

void printConfigJson() {
  char buf[512];
  snprintf(buf, sizeof(buf),
    "{\"cfg\":{\"ctrl_mode\":\"%s\",\"prot\":%d,\"buzz_passive\":%d,\"buzz_mute\":%d,"
    "\"rs485\":%d,\"pre_ms\":%lu,\"pre_short_a\":%.2f,"
    "\"dod1\":%.1f,\"dod2\":%.1f,\"dod_cut\":%.1f,"
    "\"ocp1\":%.2f,\"ocp2\":%.2f,\"ocp3\":%.2f,"
    "\"ovp4s\":%.2f,\"ovp3s\":%.2f,\"psu4s_min\":%.2f,\"psu3s_min\":%.2f,"
    "\"temp_warn\":%.1f,\"temp_cut\":%.1f,"
    "\"voff1\":%.4f,\"voff2\":%.4f,\"voff3\":%.4f,"
    "\"igain1\":%.4f,\"igain2\":%.4f,\"igain3\":%.4f,\"shunt_mohm\":%.4f}}\n",
    (cfg.controlMode == CTRL_MANUAL) ? "MANUAL" : "DEFAULT",
    cfg.protectionEnabled ? 1 : 0,
    cfg.buzzerPassive ? 1 : 0,
    cfg.buzzerMuted ? 1 : 0,
    cfg.rs485AutoTelemetry ? 1 : 0,
    static_cast<unsigned long>(cfg.preStartMs),
    cfg.preShortA,
    cfg.dodWarn1, cfg.dodWarn2, cfg.dodCutoff,
    cfg.ocpNucA, cfg.ocpMcuA, cfg.ocpSrvA,
    cfg.ovp4sV, cfg.ovp3sV, cfg.psu4sMinV, cfg.psu3sMinV,
    cfg.tempWarnC, cfg.tempCutoffC,
    cfg.vOffCh1, cfg.vOffCh2, cfg.vOffCh3,
    cfg.iGainCh1, cfg.iGainCh2, cfg.iGainCh3,
    SHUNT_EFFECTIVE_OHM * 1000.0f);
  console.print(buf);
}

const char *source4sName(PowerSourceType src) {
  switch (src) {
    case SRC_PSU:     return "PSU_19V";
    case SRC_BATTERY: return "BAT_4S";
    default:          return "OFFLINE";
  }
}

const char *source3sName(PowerSourceType src) {
  switch (src) {
    case SRC_PSU:     return "PSU_15V";
    case SRC_BATTERY: return "BAT_3S";
    default:          return "OFFLINE";
  }
}

float getBattery4sSocPercent(float packV) {
  PowerSourceType src = classify4sSource(packV);
  if (src == SRC_OFFLINE) return 0.0f;
  if (src == SRC_PSU)     return 100.0f; // Mode Power Supply 19V
  return estimateLiIonCellSoc(packV / 4.0f);
}

float getBattery3sSocPercent(float packV) {
  PowerSourceType src = classify3sSource(packV);
  if (src == SRC_OFFLINE) return 0.0f;
  if (src == SRC_PSU)     return 100.0f; // Mode Power Supply 15V
  return estimateLipoCellSoc(packV / 3.0f);
}

float getBattery4sDodPercent(float packV) {
  if (classify4sSource(packV) != SRC_BATTERY) return 0.0f;
  return 100.0f - getBattery4sSocPercent(packV);
}

float getBattery3sDodPercent(float packV) {
  if (classify3sSource(packV) != SRC_BATTERY) return 0.0f;
  return 100.0f - getBattery3sSocPercent(packV);
}

// ============================================================================
// KONTROL LOAD SWITCH & ISOLASI FAULT
// ============================================================================
void applyLoadOutputs() {
  // Selama 5 detik Pre-Start Safety Check, seluruh MOSFET WAJIB OFF
  if (systemState == SYS_PRE_START) {
    actualLoads.nuc    = false;
    actualLoads.jetson = false;
    actualLoads.opencr = false;
    actualLoads.servo  = false;
    digitalWrite(PIN_SW_NUC,    LOAD_OFF_LEVEL);
    digitalWrite(PIN_SW_JETSON, LOAD_OFF_LEVEL);
    digitalWrite(PIN_SW_OPENCR, LOAD_OFF_LEVEL);
    digitalWrite(PIN_SW_SERVO,  LOAD_OFF_LEVEL);
    return;
  }

  bool blockAll    = (activeFaults & (FAULT_OTP | FAULT_INA_COMM)) != 0;
  bool blockNuc    = blockAll || waitReconnect4s ||
                     ((activeFaults & (FAULT_CH1_OCP | FAULT_CH1_UVP | FAULT_CH1_OVP |
                                       FAULT_4S_DOD92 | FAULT_CH1_PRE_SHORT)) != 0);
  bool blockMcu    = blockAll || waitReconnect3s ||
                     ((activeFaults & (FAULT_CH2_OCP | FAULT_3S_UVP | FAULT_3S_OVP |
                                       FAULT_3S_DOD92 | FAULT_CH2_PRE_SHORT)) != 0);
  bool blockServo  = blockAll || waitReconnect3s ||
                     ((activeFaults & (FAULT_CH3_OCP | FAULT_3S_UVP | FAULT_3S_OVP |
                                       FAULT_3S_DOD92 | FAULT_CH3_PRE_SHORT)) != 0);

  if (!protectionEnabled) {
    blockNuc   = false;
    blockMcu   = false;
    blockServo = false;
  }

  actualLoads.nuc    = desiredLoads.nuc    && !blockNuc;
  actualLoads.jetson = desiredLoads.jetson && !blockMcu;
  actualLoads.opencr = desiredLoads.opencr && !blockMcu;
  actualLoads.servo  = desiredLoads.servo  && !blockServo;

  digitalWrite(PIN_SW_NUC,    actualLoads.nuc    ? LOAD_ON_LEVEL : LOAD_OFF_LEVEL);
  digitalWrite(PIN_SW_JETSON, actualLoads.jetson ? LOAD_ON_LEVEL : LOAD_OFF_LEVEL);
  digitalWrite(PIN_SW_OPENCR, actualLoads.opencr ? LOAD_ON_LEVEL : LOAD_OFF_LEVEL);
  digitalWrite(PIN_SW_SERVO,  actualLoads.servo  ? LOAD_ON_LEVEL : LOAD_OFF_LEVEL);
}

void setAllLoadsOffImmediate() {
  desiredLoads.nuc    = false;
  desiredLoads.jetson = false;
  desiredLoads.opencr = false;
  desiredLoads.servo  = false;
  applyLoadOutputs();
}

void softStartLoads() {
  // Nyalakan bertahap hanya pada rail yang lolos pre-check (aman dari short, OVP, UVP, DoD 92%)
  float v4s = chData[CH_NUC_4S].busVoltageV;
  source4s  = classify4sSource(v4s);
  bool dod4sCrit = (source4s == SRC_BATTERY) && (getBattery4sDodPercent(v4s) >= cfg.dodCutoff);
  if (dod4sCrit) {
    activeFaults |= FAULT_4S_DOD92;
  }

  bool rail4sOk = chData[CH_NUC_4S].valid &&
                  (source4s != SRC_OFFLINE) &&
                  !dod4sCrit &&
                  ((activeFaults & (FAULT_CH1_PRE_SHORT | FAULT_CH1_OVP | FAULT_CH1_UVP | FAULT_OTP | FAULT_INA_COMM)) == 0) &&
                  (v4s >= NUC_4S_CUTOFF_LOW_V) &&
                  (v4s <= cfg.ovp4sV);

  float v3s = fmaxf(chData[CH_MCU_3S].busVoltageV, chData[CH_SERVO_3S].busVoltageV);
  source3s  = classify3sSource(v3s);
  bool dod3sCrit = (source3s == SRC_BATTERY) && (getBattery3sDodPercent(v3s) >= cfg.dodCutoff);
  if (dod3sCrit) {
    activeFaults |= FAULT_3S_DOD92;
  }

  bool rail3sBaseOk = (chData[CH_MCU_3S].valid || chData[CH_SERVO_3S].valid) &&
                      (source3s != SRC_OFFLINE) &&
                      !dod3sCrit &&
                      ((activeFaults & (FAULT_3S_OVP | FAULT_3S_UVP | FAULT_OTP | FAULT_INA_COMM)) == 0) &&
                      (v3s >= BAT_3S_CUTOFF_LOW_V) &&
                      (v3s <= cfg.ovp3sV);

  bool railMcuOk   = rail3sBaseOk && ((activeFaults & FAULT_CH2_PRE_SHORT) == 0);
  bool railServoOk = rail3sBaseOk && ((activeFaults & FAULT_CH3_PRE_SHORT) == 0);

  if (railMcuOk) {
    desiredLoads.opencr = true;
    applyLoadOutputs();
    delay(BOOT_STAGGER_DELAY_MS);

    desiredLoads.jetson = true;
    applyLoadOutputs();
    delay(BOOT_STAGGER_DELAY_MS);
  }

  if (rail4sOk) {
    desiredLoads.nuc = true;
    applyLoadOutputs();
    delay(BOOT_STAGGER_DELAY_MS);
  }

  if (railServoOk) {
    desiredLoads.servo = true;
    applyLoadOutputs();
  }
}

void beginPreStartCheck() {
  systemState      = SYS_PRE_START;
  preStartBeginMs  = millis();
  preStartLastSec  = 0xFF;
  tPreShortStart[0] = tPreShortStart[1] = tPreShortStart[2] = 0;
  setAllLoadsOffImmediate();
  console.println();
  console.printf("[PRE-CHECK] MOSFET OFF selama %.1f detik: memeriksa tegangan & potensi short...\n",
                static_cast<float>(cfg.preStartMs) / 1000.0f);
}

void reloadSystem() {
  setAllLoadsOffImmediate();
  buzzer.setPattern(BuzzerController::PAT_SILENT);

#if RELOAD_USE_HARD_RESTART
  console.println("[RELOAD] Memuat ulang ESP32-S3 (ESP.restart)...");
  console.flush();
  delay(150);
  esp_restart();
#else
  console.println("\n============================================================");
  console.println("  [RELOAD] MEMUAT ULANG SISTEM BMS BRONE V2...");
  console.println("============================================================");

  // Reset seluruh state proteksi, DoD, counter energi & reconnect
  activeFaults       = FAULT_NONE;
  activeWarnings     = WARN_NONE;
  buzzerTestActive   = false;
  buzzerTestPattern  = BuzzerController::PAT_SILENT;
  waitReconnect4s    = false;
  waitReconnect3s    = false;
  dodStage4s         = 0;
  dodStage3s         = 0;
  lastDod4sPct       = 0.0f;
  lastDod3sPct       = 0.0f;
  i2cErrorCount      = 0;

  tPreShortStart[0] = tPreShortStart[1] = tPreShortStart[2] = 0;
  tOcpStart[0] = tOcpStart[1] = tOcpStart[2] = 0;
  tUvp4sStart = tOvp4sStart = tUvp3sStart = tOvp3sStart = 0;
  tDod4s92Start = tDod3s92Start = tOtpStart = 0;
  tUnplug4sStart = tUnplug3sStart = 0;
  tReconnect4sStart = tReconnect3sStart = 0;

  for (uint8_t ch = 0; ch < 3; ch++) {
    chEnergyWh[ch]  = 0.0f;
    chChargeMah[ch] = 0.0f;
  }

  // Scan ulang DS18B20 & mulai lagi Pre-Start Safety Check 5 detik
  tempBus.begin();
  buzzer.chirp(1, 70, 60);
  beginPreStartCheck();
#endif
}

// ============================================================================
// KOMUNIKASI RS-485 MAX485 (U6: TX=GPIO10, RX=GPIO11, DE_RE=GPIO12)
// ============================================================================
void rs485Begin() {
  pinMode(PIN_RS485_DE_RE, OUTPUT);
  digitalWrite(PIN_RS485_DE_RE, LOW); // Default: Receive mode (tidak mengganggu bus servo)
  uart_config_t config{};
  config.baud_rate = RS485_BAUDRATE;
  config.data_bits = UART_DATA_8_BITS;
  config.parity = UART_PARITY_DISABLE;
  config.stop_bits = UART_STOP_BITS_1;
  config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
  config.source_clk = UART_SCLK_DEFAULT;
  uart_param_config(UART_NUM_1, &config);
  uart_set_pin(UART_NUM_1, PIN_RS485_TX, PIN_RS485_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
  uart_driver_install(UART_NUM_1, 1024, 0, 0, nullptr, 0);
}

void rs485SendString(const std::string &payload) {
  digitalWrite(PIN_RS485_DE_RE, HIGH); // Mode Transmit
  delayMicroseconds(50);
  uart_write_bytes(UART_NUM_1, payload.data(), payload.size());
  uart_wait_tx_done(UART_NUM_1, pdMS_TO_TICKS(100) + 1);
  delayMicroseconds(100);
  digitalWrite(PIN_RS485_DE_RE, LOW);  // Kembali ke mode Receive
}

// ============================================================================
// PEMBACAAN SENSOR & EVALUASI PROTEKSI BMS
// ============================================================================
static bool checkDebouncedCondition(bool condition, uint32_t &startTimer,
                                    uint32_t debounceMs, uint32_t nowMs) {
  if (condition) {
    if (startTimer == 0) {
      startTimer = nowMs;
    }
    return ((nowMs - startTimer) >= debounceMs);
  } else {
    startTimer = 0;
    return false;
  }
}

void sampleSensorsAndProtect(uint32_t nowMs, float dtHours) {
  // 1. Baca pin hardware Power-Valid (PV) dari INA3221
  inaPvHigh = (digitalRead(PIN_INA_PV) == HIGH);

  // 2. Baca ketiga channel INA3221
  bool allOk = true;
  if (ina3221.isConnected()) {
    for (uint8_t ch = 0; ch < 3; ch++) {
      chData[ch] = ina3221.readChannel(ch);
      if (!chData[ch].valid) {
        allOk = false;
      } else if (dtHours > 0.0f && chData[ch].currentA > 0.0f) {
        chChargeMah[ch] += (chData[ch].currentA * 1000.0f) * dtHours;
        chEnergyWh[ch]  += chData[ch].powerW * dtHours;
      }
    }
    ina3221.readMaskEnable(inaMaskEnableReg);
  } else {
    allOk = false;
  }

  if (!allOk) {
    if (i2cErrorCount < 10) i2cErrorCount++;
    if (i2cErrorCount >= 5) {
      activeFaults |= FAULT_INA_COMM;
    }
    applyLoadOutputs();
    return;
  } else {
    i2cErrorCount = 0;
    activeFaults &= ~FAULT_INA_COMM;
  }

  // 3. Klasifikasi Sumber Daya: Baterai vs Power Supply (19V / 15V) vs Offline
  float v4s = chData[CH_NUC_4S].busVoltageV;
  float v3sMcu   = chData[CH_MCU_3S].busVoltageV;
  float v3sServo = chData[CH_SERVO_3S].busVoltageV;
  bool  p3sMcu   = (v3sMcu >= RAIL_PRESENT_MIN_V);
  bool  p3sServo = (v3sServo >= RAIL_PRESENT_MIN_V);

  // Gunakan tegangan valid terendah & tertinggi pada bus 3S
  float v3sMin = 0.0f;
  float v3sMax = 0.0f;
  if (p3sMcu && p3sServo) {
    v3sMin = fminf(v3sMcu, v3sServo);
    v3sMax = fmaxf(v3sMcu, v3sServo);
  } else if (p3sMcu) {
    v3sMin = v3sMax = v3sMcu;
  } else if (p3sServo) {
    v3sMin = v3sMax = v3sServo;
  }

  source4s = classify4sSource(v4s);
  source3s = classify3sSource(v3sMax);

  bool p4s          = (source4s != SRC_OFFLINE);
  bool bat4sPresent = (source4s == SRC_BATTERY);
  bool p3s          = (source3s != SRC_OFFLINE);
  bool bat3sPresent = (source3s == SRC_BATTERY);

  float maxTempC = tempBus.getMaxTempC();

  // ==========================================================================
  // FASE A: PRE-START SAFETY CHECK (DELAY 5 DETIK DENGAN MOSFET OFF)
  // ==========================================================================
  if (systemState == SYS_PRE_START) {
    applyLoadOutputs(); // Pastikan seluruh MOSFET tetap OFF selama pre-check

    // Cek indikasi SHORT / arus bocor abnormal saat MOSFET masih OFF
    if (checkDebouncedCondition(fabsf(chData[CH_NUC_4S].currentA) >= cfg.preShortA,
                                tPreShortStart[CH_NUC_4S], PRE_SHORT_DEBOUNCE_MS, nowMs)) {
      if ((activeFaults & FAULT_CH1_PRE_SHORT) == 0) {
        console.printf("[PRE-CHECK][BAHAYA] Terdeteksi SHORT/arus abnormal CH1 saat MOSFET OFF (%.2f A)!\n",
                      chData[CH_NUC_4S].currentA);
      }
      activeFaults |= FAULT_CH1_PRE_SHORT;
    }
    if (checkDebouncedCondition(fabsf(chData[CH_MCU_3S].currentA) >= cfg.preShortA,
                                tPreShortStart[CH_MCU_3S], PRE_SHORT_DEBOUNCE_MS, nowMs)) {
      if ((activeFaults & FAULT_CH2_PRE_SHORT) == 0) {
        console.printf("[PRE-CHECK][BAHAYA] Terdeteksi SHORT/arus abnormal CH2 saat MOSFET OFF (%.2f A)!\n",
                      chData[CH_MCU_3S].currentA);
      }
      activeFaults |= FAULT_CH2_PRE_SHORT;
    }
    if (checkDebouncedCondition(fabsf(chData[CH_SERVO_3S].currentA) >= cfg.preShortA,
                                tPreShortStart[CH_SERVO_3S], PRE_SHORT_DEBOUNCE_MS, nowMs)) {
      if ((activeFaults & FAULT_CH3_PRE_SHORT) == 0) {
        console.printf("[PRE-CHECK][BAHAYA] Terdeteksi SHORT/arus abnormal CH3 saat MOSFET OFF (%.2f A)!\n",
                      chData[CH_SERVO_3S].currentA);
      }
      activeFaults |= FAULT_CH3_PRE_SHORT;
    }

    // Cek OVP & OTP saat pre-start
    if (checkDebouncedCondition(p4s && (v4s >= cfg.ovp4sV),
                                tOvp4sStart, OVP_DEBOUNCE_MS, nowMs)) {
      activeFaults |= FAULT_CH1_OVP;
    }
    if (checkDebouncedCondition(p3s && (v3sMax >= cfg.ovp3sV),
                                tOvp3sStart, OVP_DEBOUNCE_MS, nowMs)) {
      activeFaults |= FAULT_3S_OVP;
    }
    if (checkDebouncedCondition(!isnan(maxTempC) && (maxTempC >= cfg.tempCutoffC),
                                tOtpStart, OTP_DEBOUNCE_MS, nowMs)) {
      activeFaults |= FAULT_OTP;
    }

    // Cetak hitung mundur 1 detik sekali selama pre-check
    uint32_t elapsedPre = nowMs - preStartBeginMs;
    uint8_t remainSec = (elapsedPre < cfg.preStartMs)
                            ? static_cast<uint8_t>(((cfg.preStartMs - elapsedPre) + 999UL) / 1000UL)
                            : 0;
    if (remainSec != preStartLastSec && remainSec > 0) {
      preStartLastSec = remainSec;
      if (outputMode == OUTPUT_JSON) {
        console.print(buildJsonTelemetry());
      } else {
        console.printf("[PRE-CHECK %us] 4S[%s %.2fV %.2fA] | 3S[%s %.2fV MCU:%.2fA SRV:%.2fA] | Fault:%s\n",
                      remainSec,
                      source4sName(source4s), v4s, chData[CH_NUC_4S].currentA,
                      source3sName(source3s), v3sMax, chData[CH_MCU_3S].currentA, chData[CH_SERVO_3S].currentA,
                      buildFaultString(activeFaults).c_str());
      }
    }

    if (activeFaults != FAULT_NONE) {
      buzzer.setPattern(BuzzerController::PAT_FAULT);
    } else if (!buzzerTestActive) {
      buzzer.setPattern(BuzzerController::PAT_SILENT);
    }

    // Selesai pre-check -> masuk operasi normal & aktifkan MOSFET rail yang aman
    if (elapsedPre >= cfg.preStartMs) {
      systemState = SYS_RUNNING;
      console.println("[PRE-CHECK] Pemeriksaan awal selesai.");
      if (BMS_AUTO_POWER_ON_AT_BOOT) {
        softStartLoads();
        if (activeFaults == FAULT_NONE) {
          console.println("[PRE-CHECK] Sistem AMAN -> MOSFET beban diaktifkan.");
          buzzer.chirp(2, 60, 60);
        } else {
          console.printf("[PRE-CHECK] Peringatan Fault aktif (%s) -> rail bermasalah tetap OFF!\n",
                        buildFaultString(activeFaults).c_str());
        }
      }
      lastTelemetryMs = 0; // Segera tampilkan tabel status pertama
    }
    return;
  }

  // ==========================================================================
  // FASE B: DETEKSI CABUT BATERAI (MATIKAN ALARM) & PASANG ULANG (RELOAD)
  // ==========================================================================
  // 1. Jika sedang dalam kondisi cutoff DoD 92%, cek apakah baterai sudah dicabut
  if ((activeFaults & FAULT_4S_DOD92) != 0) {
    if (checkDebouncedCondition(source4s == SRC_OFFLINE, tUnplug4sStart, UNPLUG_DEBOUNCE_MS, nowMs)) {
      activeFaults &= ~(FAULT_4S_DOD92 | FAULT_CH1_UVP);
      tDod4s92Start   = 0;
      tUvp4sStart     = 0;
      tUnplug4sStart  = 0;
      dodStage4s      = 0;
      desiredLoads.nuc = false;
      waitReconnect4s = true;
      console.println("[BMS] Baterai 4S dicabut -> dering buzzer dihentikan. Menunggu baterai/PSU dipasang kembali...");
    }
  } else {
    tUnplug4sStart = 0;
  }

  if ((activeFaults & FAULT_3S_DOD92) != 0) {
    if (checkDebouncedCondition(source3s == SRC_OFFLINE, tUnplug3sStart, UNPLUG_DEBOUNCE_MS, nowMs)) {
      activeFaults &= ~(FAULT_3S_DOD92 | FAULT_3S_UVP);
      tDod3s92Start    = 0;
      tUvp3sStart      = 0;
      tUnplug3sStart   = 0;
      dodStage3s       = 0;
      desiredLoads.jetson = false;
      desiredLoads.opencr = false;
      desiredLoads.servo  = false;
      waitReconnect3s  = true;
      console.println("[BMS] Baterai 3S dicabut -> dering buzzer dihentikan. Menunggu baterai/PSU dipasang kembali...");
    }
  } else {
    tUnplug3sStart = 0;
  }

  // 2. Jika sedang menunggu baterai dipasang kembali, cek apakah sudah terhubung lagi -> RELOAD
  if (waitReconnect4s) {
    if (checkDebouncedCondition(source4s != SRC_OFFLINE, tReconnect4sStart, RECONNECT_DEBOUNCE_MS, nowMs)) {
      console.printf("[BMS] Sumber 4S (%s %.2fV) terdeteksi terhubung kembali!\n",
                    source4sName(source4s), v4s);
      reloadSystem();
      return;
    }
  } else {
    tReconnect4sStart = 0;
  }

  if (waitReconnect3s) {
    if (checkDebouncedCondition(source3s != SRC_OFFLINE, tReconnect3sStart, RECONNECT_DEBOUNCE_MS, nowMs)) {
      console.printf("[BMS] Sumber 3S (%s %.2fV) terdeteksi terhubung kembali!\n",
                    source3sName(source3s), v3sMax);
      reloadSystem();
      return;
    }
  } else {
    tReconnect3sStart = 0;
  }

  // ==========================================================================
  // FASE C: EVALUASI DoD (75% / 85% / 92%) & WARNING (HANYA SAAT MODE BATERAI)
  // ==========================================================================
  uint32_t warns = WARN_NONE;

  // Hitung DoD aktual & update stage warning dengan histeresis 2%
  auto updateDodWarnStage = [&](bool present, float dodPct, uint8_t &stage) {
    if (!present) {
      stage = 0;
      return;
    }
    if (dodPct >= cfg.dodCutoff) {
      stage = 3;
    } else if (dodPct >= cfg.dodWarn2) {
      stage = 2;
    } else if (stage == 2 && dodPct >= (cfg.dodWarn2 - DOD_HYSTERESIS_PCT)) {
      stage = 2;
    } else if (dodPct >= cfg.dodWarn1) {
      stage = 1;
    } else if (stage >= 1 && dodPct >= (cfg.dodWarn1 - DOD_HYSTERESIS_PCT)) {
      stage = 1;
    } else {
      stage = 0;
    }
  };

  lastDod4sPct = bat4sPresent ? getBattery4sDodPercent(v4s)    : 0.0f;
  lastDod3sPct = bat3sPresent ? getBattery3sDodPercent(v3sMin) : 0.0f;

  updateDodWarnStage(bat4sPresent, lastDod4sPct, dodStage4s);
  updateDodWarnStage(bat3sPresent, lastDod3sPct, dodStage3s);

  if (dodStage4s >= 2)      warns |= WARN_4S_DOD85;
  else if (dodStage4s == 1) warns |= WARN_4S_DOD75;

  if (dodStage3s >= 2)      warns |= WARN_3S_DOD85;
  else if (dodStage3s == 1) warns |= WARN_3S_DOD75;

  if (fabsf(chData[CH_NUC_4S].currentA)   >= (cfg.ocpNucA * 0.85f)) warns |= WARN_CH1_CURR;
  if (fabsf(chData[CH_MCU_3S].currentA)   >= (cfg.ocpMcuA * 0.85f)) warns |= WARN_CH2_CURR;
  if (fabsf(chData[CH_SERVO_3S].currentA) >= (cfg.ocpSrvA * 0.85f)) warns |= WARN_CH3_CURR;

  if (!isnan(maxTempC) && maxTempC >= cfg.tempWarnC) warns |= WARN_TEMP;

  // Hanya peringatkan PV LOW jika kedua rail (4S dan 3S) memang terpasang
  if (p4s && p3s && !inaPvHigh) {
    warns |= WARN_INA_PV_LOW;
  }

  activeWarnings = warns;

  // ==========================================================================
  // FASE D: EVALUASI FAULT & PROTEKSI CUTOFF MOSFET (DEBOUNCE & LATCH)
  // ==========================================================================
  // DoD >= cutoff Li-ion 4S -> Paksa MATI Sgn_Mk_NUC + Dering Nokia 1x lalu panjang
  if (checkDebouncedCondition(bat4sPresent && (lastDod4sPct >= cfg.dodCutoff),
                              tDod4s92Start, DOD_CUTOFF_DEBOUNCE_MS, nowMs)) {
    if ((activeFaults & FAULT_4S_DOD92) == 0) {
      console.println("[CUTOFF] Li-ion 4S menyentuh DoD >= batas cutoff! Mematikan Sgn_Mk_NUC (MOSFET OFF)...");
    }
    activeFaults |= FAULT_4S_DOD92;
    if (protectionEnabled) {
      desiredLoads.nuc = false;
    }
  }

  // DoD >= cutoff LiPo 3S -> Paksa MATI Sgn_Mk_Jetson/OpenCR/Servo + Dering Nokia 1x lalu panjang
  if (checkDebouncedCondition(bat3sPresent && (lastDod3sPct >= cfg.dodCutoff),
                              tDod3s92Start, DOD_CUTOFF_DEBOUNCE_MS, nowMs)) {
    if ((activeFaults & FAULT_3S_DOD92) == 0) {
      console.println("[CUTOFF] LiPo 3S menyentuh DoD >= batas cutoff! Mematikan Sgn_Mk_Jetson/OpenCR/Servo (MOSFET OFF)...");
    }
    activeFaults |= FAULT_3S_DOD92;
    if (protectionEnabled) {
      desiredLoads.jetson = false;
      desiredLoads.opencr = false;
      desiredLoads.servo  = false;
    }
  }

  if (checkDebouncedCondition(fabsf(chData[CH_NUC_4S].currentA) >= cfg.ocpNucA,
                              tOcpStart[CH_NUC_4S], OCP_DEBOUNCE_MS, nowMs)) {
    activeFaults |= FAULT_CH1_OCP;
  }
  if (checkDebouncedCondition(fabsf(chData[CH_MCU_3S].currentA) >= cfg.ocpMcuA,
                              tOcpStart[CH_MCU_3S], OCP_DEBOUNCE_MS, nowMs)) {
    activeFaults |= FAULT_CH2_OCP;
  }
  if (checkDebouncedCondition(fabsf(chData[CH_SERVO_3S].currentA) >= cfg.ocpSrvA,
                              tOcpStart[CH_SERVO_3S], OCP_DEBOUNCE_MS, nowMs)) {
    activeFaults |= FAULT_CH3_OCP;
  }

  // Hard UVP (hanya mode baterai) & OVP (berlaku untuk baterai maupun PSU) Rail 4S
  if (checkDebouncedCondition(bat4sPresent && (v4s <= NUC_4S_CUTOFF_LOW_V),
                              tUvp4sStart, UVP_DEBOUNCE_MS, nowMs)) {
    activeFaults |= FAULT_CH1_UVP;
  }
  if (checkDebouncedCondition(p4s && (v4s >= cfg.ovp4sV),
                              tOvp4sStart, OVP_DEBOUNCE_MS, nowMs)) {
    activeFaults |= FAULT_CH1_OVP;
  }

  // Hard UVP (hanya mode baterai) & OVP (berlaku untuk baterai maupun PSU) Rail 3S
  if (checkDebouncedCondition(bat3sPresent && (v3sMin <= BAT_3S_CUTOFF_LOW_V),
                              tUvp3sStart, UVP_DEBOUNCE_MS, nowMs)) {
    activeFaults |= FAULT_3S_UVP;
  }
  if (checkDebouncedCondition(p3s && (v3sMax >= cfg.ovp3sV),
                              tOvp3sStart, OVP_DEBOUNCE_MS, nowMs)) {
    activeFaults |= FAULT_3S_OVP;
  }

  // Over-Temperature Protection (DS18B20 U3 & U4)
  bool overTemp = !isnan(maxTempC) && (maxTempC >= cfg.tempCutoffC);
  if (checkDebouncedCondition(overTemp, tOtpStart, OTP_DEBOUNCE_MS, nowMs)) {
    activeFaults |= FAULT_OTP;
  }

  // 5. Terapkan output load switch MOSFET & pilih pola buzzer prioritas
  applyLoadOutputs();

  if (buzzerTestActive) {
    buzzer.setPattern(buzzerTestPattern);
  } else if ((activeFaults & (FAULT_4S_DOD92 | FAULT_3S_DOD92)) != 0 ||
             dodStage4s >= 3 || dodStage3s >= 3) {
    // Prioritas 1: Baterai 4S atau 3S menyentuh DoD >= 92% -> Dering Nokia 1x lalu menyala panjang
    buzzer.setPattern(BuzzerController::PAT_NOKIA);
  } else if (activeFaults != FAULT_NONE) {
    // Prioritas 2: Fault kritis lain (PRE_SHORT / OCP / OVP / UVP / OTP / I2C)
    buzzer.setPattern(BuzzerController::PAT_FAULT);
  } else if (dodStage4s == 2) {
    // Prioritas 3a: Li-ion 4S DoD 85% -> Beep 2x setiap 0.5 detik
    buzzer.setPattern(BuzzerController::PAT_4S_DOD85);
  } else if (dodStage3s == 2) {
    // Prioritas 3b: LiPo 3S DoD 85% -> Beep 1x setiap 0.5 detik
    buzzer.setPattern(BuzzerController::PAT_3S_DOD85);
  } else if (dodStage4s == 1) {
    // Prioritas 4a: Li-ion 4S DoD 75% -> Beep 2x setiap 2 detik
    buzzer.setPattern(BuzzerController::PAT_4S_DOD75);
  } else if (dodStage3s == 1) {
    // Prioritas 4b: LiPo 3S DoD 75% -> Beep 1x setiap 2 detik
    buzzer.setPattern(BuzzerController::PAT_3S_DOD75);
  } else if (activeWarnings != WARN_NONE) {
    // Prioritas 5: Peringatan non-DoD (arus / suhu / PV)
    buzzer.setPattern(BuzzerController::PAT_WARN);
  } else {
    buzzer.setPattern(BuzzerController::PAT_SILENT);
  }
}

// ============================================================================
// FORMATTING TELEMETRI (TABEL MANUSIA & JSON MESIN)
// ============================================================================
std::string buildFaultString(uint32_t f) {
  if (f == FAULT_NONE) return "NONE";
  std::string s;
  if (f & FAULT_CH1_PRE_SHORT) s += "CH1_PRE_SHORT ";
  if (f & FAULT_CH2_PRE_SHORT) s += "CH2_PRE_SHORT ";
  if (f & FAULT_CH3_PRE_SHORT) s += "CH3_PRE_SHORT ";
  if (f & FAULT_4S_DOD92)      s += "4S_DOD92(CUTOFF_NUC) ";
  if (f & FAULT_3S_DOD92)      s += "3S_DOD92(CUTOFF_3S) ";
  if (f & FAULT_CH1_OCP)       s += "CH1_OCP ";
  if (f & FAULT_CH1_UVP)       s += "CH1_UVP ";
  if (f & FAULT_CH1_OVP)       s += "CH1_OVP ";
  if (f & FAULT_CH2_OCP)       s += "CH2_OCP ";
  if (f & FAULT_CH3_OCP)       s += "CH3_OCP ";
  if (f & FAULT_3S_UVP)        s += "3S_UVP ";
  if (f & FAULT_3S_OVP)        s += "3S_OVP ";
  if (f & FAULT_OTP)           s += "OTP ";
  if (f & FAULT_INA_COMM)      s += "INA_I2C ";
  trimText(s);
  return s;
}

std::string buildWarnString(uint32_t w) {
  if (w == WARN_NONE) return "NONE";
  std::string s;
  if (w & WARN_4S_DOD85)   s += "4S_DOD85(2x/0.5s) ";
  if (w & WARN_4S_DOD75)   s += "4S_DOD75(2x/2s) ";
  if (w & WARN_3S_DOD85)   s += "3S_DOD85(1x/0.5s) ";
  if (w & WARN_3S_DOD75)   s += "3S_DOD75(1x/2s) ";
  if (w & WARN_CH1_CURR)   s += "CH1_HI_I ";
  if (w & WARN_CH2_CURR)   s += "CH2_HI_I ";
  if (w & WARN_CH3_CURR)   s += "CH3_HI_I ";
  if (w & WARN_TEMP)       s += "HI_TEMP ";
  if (w & WARN_INA_PV_LOW) s += "PV_LOW ";
  trimText(s);
  return s;
}

std::string buildJsonTelemetry() {
  float v4s = chData[CH_NUC_4S].busVoltageV;
  float v3s = (chData[CH_MCU_3S].busVoltageV >= RAIL_PRESENT_MIN_V)
                  ? chData[CH_MCU_3S].busVoltageV
                  : chData[CH_SERVO_3S].busVoltageV;

  PowerSourceType src4s = classify4sSource(v4s);
  PowerSourceType src3s = classify3sSource(v3s);

  float soc4s = getBattery4sSocPercent(v4s);
  float dod4s = getBattery4sDodPercent(v4s);
  float soc3s = getBattery3sSocPercent(v3s);
  float dod3s = getBattery3sDodPercent(v3s);
  float totalW = chData[0].powerW + chData[1].powerW + chData[2].powerW;

  char buf[900];
  float t0 = tempBus.isSensorValid(0) ? tempBus.getTempC(0) : -127.0f;
  float t1 = tempBus.isSensorValid(1) ? tempBus.getTempC(1) : -127.0f;
  uint32_t preRemMs = 0;
  if (systemState == SYS_PRE_START) {
    uint32_t el = millis() - preStartBeginMs;
    preRemMs = (el < cfg.preStartMs) ? (cfg.preStartMs - el) : 0;
  }

  snprintf(buf, sizeof(buf),
    "{\"ms\":%lu,\"state\":\"%s\",\"pre_rem_ms\":%lu,\"ctrl\":\"%s\","
    "\"ch1_nuc\":{\"src\":\"%s\",\"v\":%.3f,\"v_raw\":%.3f,\"i\":%.3f,\"p\":%.2f,\"shunt_mv\":%.2f,\"mah\":%.1f,\"soc\":%.1f,\"dod\":%.1f},"
    "\"ch2_mcu\":{\"src\":\"%s\",\"v\":%.3f,\"v_raw\":%.3f,\"i\":%.3f,\"p\":%.2f,\"shunt_mv\":%.2f,\"mah\":%.1f,\"soc\":%.1f,\"dod\":%.1f},"
    "\"ch3_srv\":{\"v\":%.3f,\"v_raw\":%.3f,\"i\":%.3f,\"p\":%.2f,\"shunt_mv\":%.2f,\"mah\":%.1f},"
    "\"total_w\":%.2f,"
    "\"temp_c\":[%.2f,%.2f],"
    "\"pv\":%d,"
    "\"sw\":{\"nuc\":%d,\"jet\":%d,\"ocr\":%d,\"srv\":%d},"
    "\"buzz\":{\"pat\":%u,\"mute\":%d,\"passive\":%d},"
    "\"wait_rec\":[%d,%d],"
    "\"prot\":%d,\"warn\":%lu,\"fault\":%lu}\n",
    static_cast<unsigned long>(millis()),
    (systemState == SYS_PRE_START) ? "PRE_CHECK" : "RUNNING",
    static_cast<unsigned long>(preRemMs),
    (cfg.controlMode == CTRL_MANUAL) ? "MANUAL" : "DEFAULT",
    source4sName(src4s),
    chData[CH_NUC_4S].busVoltageV,   chData[CH_NUC_4S].rawBusVoltageV,   chData[CH_NUC_4S].currentA,   chData[CH_NUC_4S].powerW,
    chData[CH_NUC_4S].shuntVoltageMV, chChargeMah[CH_NUC_4S], soc4s, dod4s,
    source3sName(src3s),
    chData[CH_MCU_3S].busVoltageV,   chData[CH_MCU_3S].rawBusVoltageV,   chData[CH_MCU_3S].currentA,   chData[CH_MCU_3S].powerW,
    chData[CH_MCU_3S].shuntVoltageMV, chChargeMah[CH_MCU_3S], soc3s, dod3s,
    chData[CH_SERVO_3S].busVoltageV, chData[CH_SERVO_3S].rawBusVoltageV, chData[CH_SERVO_3S].currentA, chData[CH_SERVO_3S].powerW,
    chData[CH_SERVO_3S].shuntVoltageMV, chChargeMah[CH_SERVO_3S],
    totalW,
    t0, t1,
    inaPvHigh ? 1 : 0,
    actualLoads.nuc ? 1 : 0, actualLoads.jetson ? 1 : 0,
    actualLoads.opencr ? 1 : 0, actualLoads.servo ? 1 : 0,
    static_cast<unsigned>(buzzer.getPattern()),
    buzzer.isMuted() ? 1 : 0,
    buzzer.isPassiveMode() ? 1 : 0,
    waitReconnect4s ? 1 : 0,
    waitReconnect3s ? 1 : 0,
    protectionEnabled ? 1 : 0,
    static_cast<unsigned long>(activeWarnings),
    static_cast<unsigned long>(activeFaults));

  return std::string(buf);
}

static void publishApSample() {
  BroneAp::Sample sample{};
  sample.uptimeMs = millis();
  sample.warnings = activeWarnings;
  sample.faults = activeFaults;
  for (uint8_t ch = 0; ch < 3; ++ch) {
    sample.voltage[ch] = chData[ch].busVoltageV;
    sample.current[ch] = chData[ch].currentA;
    sample.power[ch] = chData[ch].powerW;
  }
  const float v3s = sample.voltage[1] >= RAIL_PRESENT_MIN_V ? sample.voltage[1] : sample.voltage[2];
  sample.source[0] = classify4sSource(sample.voltage[0]);
  sample.source[1] = classify3sSource(v3s);
  sample.depth[0] = getBattery4sDodPercent(sample.voltage[0]);
  sample.depth[1] = getBattery3sDodPercent(v3s);
  for (uint8_t sensor = 0; sensor < 2; ++sensor) {
    sample.temperature[sensor] = tempBus.isSensorValid(sensor) ? tempBus.getTempC(sensor) : NAN;
  }
  sample.switches = actualLoads.nuc | (actualLoads.jetson << 1) |
                    (actualLoads.opencr << 2) | (actualLoads.servo << 3);
  sample.flags = (systemState == SYS_PRE_START) | ((cfg.controlMode == CTRL_MANUAL) << 1) |
                 (inaPvHigh << 2);
  BroneAp::publishSample(sample);
}

void printTableTelemetry() {
  float v4s = chData[CH_NUC_4S].busVoltageV;
  float v3s = (chData[CH_MCU_3S].busVoltageV >= RAIL_PRESENT_MIN_V)
                  ? chData[CH_MCU_3S].busVoltageV
                  : chData[CH_SERVO_3S].busVoltageV;

  PowerSourceType src4s = classify4sSource(v4s);
  PowerSourceType src3s = classify3sSource(v3s);
  float totalW = chData[0].powerW + chData[1].powerW + chData[2].powerW;

  console.println("==========================================================================");
  console.printf(" [%s v%s] %s | Mode: %s | Up: %lus | INA@0x%02X | PV:%s | Prot:%s\n",
                FW_NAME, FW_VERSION,
                (systemState == SYS_PRE_START) ? "PRE-CHECK" : "RUNNING",
                (cfg.controlMode == CTRL_MANUAL) ? "MANUAL" : "DEFAULT",
                static_cast<unsigned long>(millis() / 1000UL),
                ina3221.getAddress(),
                inaPvHigh ? "HI" : "LO",
                protectionEnabled ? "ON" : "OFF");
  console.println("--------------------------------------------------------------------------");
  console.println(" CH | Rail / Beban      | Teg (V) | Shunt(mV)| Arus (A) | Daya(W) |  mAh  ");
  console.println("----+-------------------+---------+----------+----------+---------+-------");

  const char *labels[3] = {
    (src4s == SRC_PSU) ? "NUC (PSU 19V)    " : "NUC (4S Li-ion)  ",
    (src3s == SRC_PSU) ? "MCU (PSU 15V)    " : "MCU (Jetson+OCR) ",
    (src3s == SRC_PSU) ? "Servo (PSU 15V)  " : "Servo XM530 (3S) "
  };

  for (uint8_t ch = 0; ch < 3; ch++) {
    if (!chData[ch].valid) {
      console.printf(" CH%u| %s |  ERROR  |  ERROR   |  ERROR   |  ERROR  |  ---\n",
                    ch + 1, labels[ch]);
    } else {
      console.printf(" CH%u| %s | %7.3f | %8.2f | %8.3f | %7.2f | %6.1f\n",
                    ch + 1, labels[ch],
                    chData[ch].busVoltageV,
                    chData[ch].shuntVoltageMV,
                    chData[ch].currentA,
                    chData[ch].powerW,
                    chChargeMah[ch]);
    }
  }

  console.println("--------------------------------------------------------------------------");

  // Status Sumber Daya Rail 4S (Baterai Li-ion 4S / Power Supply 19V)
  console.print(" Rail 4S (NUC)     : ");
  if (src4s == SRC_OFFLINE) {
    if (waitReconnect4s) {
      console.println("DICABUT [MENUNGGU PASANG ULANG -> AUTO RELOAD]");
    } else {
      console.println("OFFLINE");
    }
  } else if (src4s == SRC_PSU) {
    console.printf("[POWER SUPPLY INPUT 19V] (%.3f V)\n", v4s);
  } else {
    float soc4s = getBattery4sSocPercent(v4s);
    float dod4s = 100.0f - soc4s;
    console.printf("BATERAI Li-ion 4S | SoC %5.1f%% | DoD %5.1f%% | %.3f V\n", soc4s, dod4s, v4s);
  }

  // Status Sumber Daya Rail 3S (Baterai LiPo 3S / Power Supply 15V)
  console.print(" Rail 3S (MCU+Srv) : ");
  if (src3s == SRC_OFFLINE) {
    if (waitReconnect3s) {
      console.printf("DICABUT [MENUNGGU PASANG ULANG -> AUTO RELOAD] | Total: %.2f W\n", totalW);
    } else {
      console.printf("OFFLINE | Total Daya: %.2f W\n", totalW);
    }
  } else if (src3s == SRC_PSU) {
    console.printf("[POWER SUPPLY INPUT 15V] (%.3f V) | Total: %.2f W\n", v3s, totalW);
  } else {
    float soc3s = getBattery3sSocPercent(v3s);
    float dod3s = 100.0f - soc3s;
    console.printf("BATERAI LiPo 3S   | SoC %5.1f%% | DoD %5.1f%% | %.3f V | Total: %.2f W\n",
                  soc3s, dod3s, v3s, totalW);
  }

  // Status Suhu DS18B20
  console.printf(" Suhu DS18B20 (%u sensor): ", tempBus.getSensorCount());
  if (tempBus.getSensorCount() == 0) {
    console.print("Tidak terdeteksi (cek GPIO7 / pull-up 4.7k)");
  } else {
    for (uint8_t i = 0; i < tempBus.getSensorCount(); i++) {
      if (i > 0) console.print(" | ");
      if (tempBus.isSensorValid(i)) {
        console.printf("T%u=%.2f C", i + 1, tempBus.getTempC(i));
      } else {
        console.printf("T%u=WAIT/ERR", i + 1);
      }
    }
  }
  console.println();

  // Status Saklar Beban & Fault
  console.printf(" Switch: NUC=%s | JETSON=%s | OPENCR=%s | SERVO=%s | Buzzer=%s(%s)\n",
                actualLoads.nuc    ? "ON " : "OFF",
                actualLoads.jetson ? "ON " : "OFF",
                actualLoads.opencr ? "ON " : "OFF",
                actualLoads.servo  ? "ON " : "OFF",
                buzzer.isMuted()   ? "MUTE" : "AKTIF",
                buzzer.isPassiveMode() ? "Passive" : "Active");

  console.printf(" Warn  : %s\n", buildWarnString(activeWarnings).c_str());
  console.printf(" Fault : %s\n", buildFaultString(activeFaults).c_str());
}

void publishTelemetry() {
  if (outputMode == OUTPUT_JSON) {
    std::string json = buildJsonTelemetry();
    console.print(json);
    if (rs485AutoTelemetry) {
      rs485SendString(json);
    }
  } else {
    printTableTelemetry();
    if (rs485AutoTelemetry) {
      rs485SendString(buildJsonTelemetry());
    }
  }
}

// ============================================================================
// DIAGNOSTIK I2C & SERIAL CLI INTERAKTIF
// ============================================================================
void runI2cScan() {
  console.println("\n[I2C SCAN] SDA=GPIO8, SCL=GPIO9 ...");
  uint8_t found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    if (sensorBus && i2c_master_probe(sensorBus, addr, 20) == ESP_OK) {
      console.printf("  -> Perangkat ditemukan di 0x%02X", addr);
      if (addr >= 0x40 && addr <= 0x43) console.print(" (kandidat INA3221)");
      console.println();
      found++;
    }
  }
  if (found == 0) {
    console.println("  -> Tidak ada perangkat I2C ditemukan! Cek koneksi SDA/SCL & 3V3_esp.");
  } else {
    console.printf("Total perangkat: %u | Shunt efektif: %.6f Ohm (%.4f mOhm)\n",
                  found, SHUNT_EFFECTIVE_OHM, SHUNT_EFFECTIVE_OHM * 1000.0f);
  }
}

void printHelp() {
  console.println("  wifi                 Show dashboard SSID and password");
  console.println("  wifi password <text> Save a new dashboard password (requires reboot)");
  console.println("\n--- PERINTAH SERIAL CLI BMS BRONE V2 ---");
  console.println("  help                : Tampilkan daftar perintah");
  console.println("  status              : Cetak telemetri saat ini");
  console.println("  sysmode default|manual : Pilih mode Default (otomatis) / Manual (user)");
  console.println("  getcfg              : Kirim konfigurasi BMS aktif (JSON)");
  console.println("  set <key> <val>     : Ubah parameter (hanya di mode MANUAL)");
  console.println("  savecfg | loaddef   : Simpan ke Flash ESP32 / kembalikan Default pabrik");
  console.println("  nuc on|off          : Kontrol switch Intel NUC (GPIO2, mode MANUAL)");
  console.println("  jetson on|off       : Kontrol switch Jetson (GPIO3)");
  console.println("  opencr on|off       : Kontrol switch OpenCR (GPIO5)");
  console.println("  servo on|off        : Kontrol switch Servo (GPIO6)");
  console.println("  all on|off          : Nyalakan / matikan semua beban");
  console.println("  reset               : Reset semua fault yang terkunci (latch)");
  console.println("  reload              : Muat ulang sistem (mulai ulang cek aman 5 detik)");
  console.println("  cal                 : Kalibrasi offset nol arus (beban dimatikan sesaat)");
  console.println("  calv <4s|3s|1|2|3> <V>: Kalibrasi offset tegangan terhadap multimeter");
  console.println("  prot on|off         : Aktifkan / nonaktifkan auto-cutoff proteksi");
  console.println("  stream on|off       : Mulai / jeda tampilan telemetri berkala");
  console.println("  mode table|json     : Ubah format output (Tabel / JSON)");
  console.println("  mute | unmute       : Bisu / aktifkan buzzer (GPIO1)");
  console.println("  buzz passive|active : Pilih mode buzzer (passive=melodi Nokia, active=irama)");
  console.println("  testbuzz <pola>     : Tes bunyi buzzer (4s75|4s85|3s75|3s85|nokia|off)");
  console.println("  rs485 on|off|send   : Kontrol pengiriman telemetri JSON via MAX485");
  console.println("  i2c                 : Scan bus I2C & tampilkan info shunt");
  console.println("----------------------------------------\n");
}

void processCommand(const char *rawCmd) {
  constexpr char passwordPrefix[] = "wifi password ";
  if (strncmp(rawCmd, passwordPrefix, sizeof(passwordPrefix) - 1) == 0) {
    BroneAp::savePassword(rawCmd + sizeof(passwordPrefix) - 1);
    return;
  }
  std::string cmd = std::string(rawCmd);
  trimText(cmd);
  std::transform(cmd.begin(), cmd.end(), cmd.begin(), [](unsigned char c) { return std::tolower(c); });
  if (cmd.length() == 0) return;

  auto requireManualMode = [&]() -> bool {
    if (cfg.controlMode != CTRL_MANUAL) {
      console.println("[MODE] BMS dalam mode DEFAULT (otomatis). Ubah ke mode MANUAL dulu ('sysmode manual').");
      return false;
    }
    return true;
  };

  if (cmd == "help" || cmd == "?") {
    printHelp();
  } else if (cmd == "wifi") {
    BroneAp::printNetwork();
  } else if (cmd == "status") {
    publishTelemetry();
  } else if (cmd == "getcfg") {
    printConfigJson();
  } else if (cmd == "sysmode default" || cmd == "sysmode auto") {
    cfg.controlMode = CTRL_DEFAULT;
    cfg.setDefaultThresholdsOnly();
    buzzerTestActive  = false;
    buzzerTestPattern = BuzzerController::PAT_SILENT;
    applyRuntimeConfigToHardware();
    applyLoadOutputs();
    console.println("[MODE] Beralih ke MODE DEFAULT (Otomatis Bawaan BMS).");
    printConfigJson();
  } else if (cmd == "sysmode manual") {
    cfg.controlMode = CTRL_MANUAL;
    console.println("[MODE] Beralih ke MODE MANUAL (Pengaturan Penuh oleh User).");
    printConfigJson();
  } else if (cmd == "savecfg") {
    saveConfigToNvs();
    console.println("[CFG] Pengaturan disimpan permanen ke Flash NVS ESP32.");
    printConfigJson();
  } else if (cmd == "loaddef") {
    cfg.setFactoryDefaults();
    buzzerTestActive  = false;
    buzzerTestPattern = BuzzerController::PAT_SILENT;
    if (prefs.begin("bms_brone", false)) {
      prefs.clear();
      prefs.end();
    }
    applyRuntimeConfigToHardware();
    applyLoadOutputs();
    console.println("[CFG] Seluruh pengaturan dikembalikan ke DEFAULT PABRIK.");
    printConfigJson();
  } else if (cmd.starts_with("set ")) {
    if (!requireManualMode()) return;
    int sp1 = cmd.find(' ');
    int sp2 = cmd.find(' ', sp1 + 1);
    if (sp2 > sp1) {
      std::string key = cmd.substr(sp1 + 1, sp2 - sp1 - 1);
      float val  = strtof(cmd.c_str() + sp2 + 1, nullptr);
      bool ok = true;
      if (key == "pre_ms" && val >= 0.0f && val <= 30000.0f)            cfg.preStartMs = static_cast<uint32_t>(val);
      else if (key == "pre_short_a" && val >= 0.1f && val <= 15.0f)     cfg.preShortA = val;
      else if (key == "dod1" && val >= 10.0f && val <= 90.0f)           cfg.dodWarn1 = val;
      else if (key == "dod2" && val >= 20.0f && val <= 95.0f)           cfg.dodWarn2 = val;
      else if (key == "dod_cut" && val >= 50.0f && val <= 99.0f)        cfg.dodCutoff = val;
      else if (key == "ocp1" && val >= 1.0f && val <= 18.0f)            cfg.ocpNucA = val;
      else if (key == "ocp2" && val >= 1.0f && val <= 18.0f)            cfg.ocpMcuA = val;
      else if (key == "ocp3" && val >= 1.0f && val <= 18.0f)            cfg.ocpSrvA = val;
      else if (key == "ovp4s" && val >= 15.0f && val <= 26.0f)          cfg.ovp4sV = val;
      else if (key == "ovp3s" && val >= 12.0f && val <= 20.0f)          cfg.ovp3sV = val;
      else if (key == "psu4s_min" && val >= 16.5f && val <= 20.0f)      cfg.psu4sMinV = val;
      else if (key == "psu3s_min" && val >= 12.6f && val <= 16.0f)      cfg.psu3sMinV = val;
      else if (key == "temp_warn" && val >= 25.0f && val <= 90.0f)      cfg.tempWarnC = val;
      else if (key == "temp_cut" && val >= 30.0f && val <= 110.0f)      cfg.tempCutoffC = val;
      else if (key == "voff1" && val >= -2.0f && val <= 2.0f)           cfg.vOffCh1 = val;
      else if (key == "voff2" && val >= -2.0f && val <= 2.0f)           cfg.vOffCh2 = val;
      else if (key == "voff3" && val >= -2.0f && val <= 2.0f)           cfg.vOffCh3 = val;
      else if (key == "igain1" && val >= 0.5f && val <= 1.5f)           cfg.iGainCh1 = val;
      else if (key == "igain2" && val >= 0.5f && val <= 1.5f)           cfg.iGainCh2 = val;
      else if (key == "igain3" && val >= 0.5f && val <= 1.5f)           cfg.iGainCh3 = val;
      else ok = false;

      if (ok) {
        applyRuntimeConfigToHardware();
        console.printf("[SET] %s = %.4f\n", key.c_str(), val);
        printConfigJson();
      } else {
        console.printf("[SET] Parameter tidak dikenal atau di luar batas: '%s'\n", key.c_str());
      }
    } else {
      console.println("[SET] Format: set <key> <value>");
    }
  } else if (cmd == "nuc on") {
    if (!requireManualMode()) return;
    desiredLoads.nuc = true;
    applyLoadOutputs();
    console.println("[CMD] NUC -> ON");
  } else if (cmd == "nuc off") {
    if (!requireManualMode()) return;
    desiredLoads.nuc = false;
    applyLoadOutputs();
    console.println("[CMD] NUC -> OFF");
  } else if (cmd == "jetson on") {
    if (!requireManualMode()) return;
    desiredLoads.jetson = true;
    applyLoadOutputs();
    console.println("[CMD] JETSON -> ON");
  } else if (cmd == "jetson off") {
    if (!requireManualMode()) return;
    desiredLoads.jetson = false;
    applyLoadOutputs();
    console.println("[CMD] JETSON -> OFF");
  } else if (cmd == "opencr on") {
    if (!requireManualMode()) return;
    desiredLoads.opencr = true;
    applyLoadOutputs();
    console.println("[CMD] OPENCR -> ON");
  } else if (cmd == "opencr off") {
    if (!requireManualMode()) return;
    desiredLoads.opencr = false;
    applyLoadOutputs();
    console.println("[CMD] OPENCR -> OFF");
  } else if (cmd == "servo on") {
    if (!requireManualMode()) return;
    desiredLoads.servo = true;
    applyLoadOutputs();
    console.println("[CMD] SERVO -> ON");
  } else if (cmd == "servo off") {
    if (!requireManualMode()) return;
    desiredLoads.servo = false;
    applyLoadOutputs();
    console.println("[CMD] SERVO -> OFF");
  } else if (cmd == "all on") {
    if (!requireManualMode()) return;
    desiredLoads.nuc = desiredLoads.jetson = desiredLoads.opencr = desiredLoads.servo = true;
    applyLoadOutputs();
    console.println("[CMD] SEMUA BEBAN -> ON (tunduk pada status proteksi/fault)");
  } else if (cmd == "all off") {
    if (!requireManualMode()) return;
    setAllLoadsOffImmediate();
    console.println("[CMD] SEMUA BEBAN -> OFF");
  } else if (cmd == "reset") {
    activeFaults = FAULT_NONE;
    tPreShortStart[0] = tPreShortStart[1] = tPreShortStart[2] = 0;
    tOcpStart[0] = tOcpStart[1] = tOcpStart[2] = 0;
    tUvp4sStart = tOvp4sStart = tUvp3sStart = tOvp3sStart = tOtpStart = 0;
    tDod4s92Start = tDod3s92Start = 0;
    tUnplug4sStart = tUnplug3sStart = tReconnect4sStart = tReconnect3sStart = 0;
    waitReconnect4s = waitReconnect3s = false;
    dodStage4s = dodStage3s = 0;
    applyLoadOutputs();
    buzzer.chirp(1, 50, 50);
    console.println("[CMD] Semua latched fault & cutoff DoD di-reset. Gunakan 'all on' jika ingin menyalakan ulang beban.");
  } else if (cmd == "reload") {
    reloadSystem();
  } else if (cmd == "cal") {
    console.println("[CAL] Mematikan beban sementara untuk kalibrasi 0A...");
    LoadStates saved = desiredLoads;
    setAllLoadsOffImmediate();
    delay(250);
    ina3221.calibrateZeroOffset(20);
    console.printf("[CAL] Offset selesai: CH1=%.4f A, CH2=%.4f A, CH3=%.4f A\n",
                  ina3221.getCurrentOffset(0),
                  ina3221.getCurrentOffset(1),
                  ina3221.getCurrentOffset(2));
    desiredLoads = saved;
    applyLoadOutputs();
  } else if (cmd.starts_with("calv ")) {
    // Format: "calv 4s 16.635" atau "calv 3s 11.777" atau "calv 1 16.635"
    int sp1 = cmd.find(' ');
    int sp2 = cmd.find(' ', sp1 + 1);
    if (sp2 > sp1) {
      std::string target = cmd.substr(sp1 + 1, sp2 - sp1 - 1);
      float refV = strtof(cmd.c_str() + sp2 + 1, nullptr);
      if (refV > 1.0f && refV < 30.0f) {
        auto applyCalCh = [&](uint8_t ch) {
          INA3221Driver::ChannelData d = ina3221.readChannel(ch);
          if (d.valid && d.rawBusVoltageV >= 0.50f) {
            float newOffset = refV - (d.sourceVoltageV * ina3221.getVoltageGain(ch));
            ina3221.setVoltageCalibration(ch, ina3221.getVoltageGain(ch), newOffset);
            if (ch == CH_NUC_4S)   cfg.vOffCh1 = newOffset;
            if (ch == CH_MCU_3S)   cfg.vOffCh2 = newOffset;
            if (ch == CH_SERVO_3S) cfg.vOffCh3 = newOffset;
            console.printf("[CALV] CH%u: raw=%.3fV -> ref=%.3fV | offset baru = %+.4f V\n",
                          ch + 1, d.rawBusVoltageV, refV, newOffset);
            printConfigJson();
          } else {
            console.printf("[CALV] CH%u tidak aktif / belum terhubung.\n", ch + 1);
          }
        };

        if (target == "4s" || target == "1") {
          applyCalCh(CH_NUC_4S);
        } else if (target == "3s") {
          applyCalCh(CH_MCU_3S);
          applyCalCh(CH_SERVO_3S);
        } else if (target == "2") {
          applyCalCh(CH_MCU_3S);
        } else if (target == "3") {
          applyCalCh(CH_SERVO_3S);
        } else {
          console.println("[CALV] Target tidak valid. Gunakan: 4s, 3s, 1, 2, atau 3.");
        }
      } else {
        console.println("[CALV] Nilai tegangan referensi tidak valid.");
      }
    } else {
      console.println("[CALV] Format: calv <4s|3s|1|2|3> <tegangan_V>");
    }
  } else if (cmd == "prot on") {
    cfg.protectionEnabled = true;
    protectionEnabled = true;
    applyLoadOutputs();
    console.println("[CMD] Auto-proteksi -> ON");
    printConfigJson();
  } else if (cmd == "prot off") {
    if (!requireManualMode()) return;
    cfg.protectionEnabled = false;
    protectionEnabled = false;
    applyLoadOutputs();
    console.println("[CMD] PERINGATAN: Auto-proteksi -> OFF (mode pengujian)");
    printConfigJson();
  } else if (cmd == "stream on") {
    streamEnabled = true;
    console.println("[CMD] Stream telemetri -> ON");
  } else if (cmd == "stream off") {
    streamEnabled = false;
    console.println("[CMD] Stream telemetri -> OFF");
  } else if (cmd == "mode table") {
    outputMode = OUTPUT_TABLE;
    console.println("[CMD] Mode output -> TABLE");
  } else if (cmd == "mode json") {
    outputMode = OUTPUT_JSON;
    console.println("[CMD] Mode output -> JSON");
  } else if (cmd == "mute") {
    cfg.buzzerMuted = true;
    buzzer.setMuted(true);
    console.println("[CMD] Buzzer -> MUTE");
    printConfigJson();
  } else if (cmd == "unmute") {
    cfg.buzzerMuted = false;
    buzzer.setMuted(false);
    console.println("[CMD] Buzzer -> AKTIF");
    printConfigJson();
  } else if (cmd == "buzz passive") {
    cfg.buzzerPassive = true;
    buzzer.setPassiveMode(true);
    console.println("[CMD] Mode Buzzer -> PASSIVE (melodi nada Nokia via tone())");
    printConfigJson();
  } else if (cmd == "buzz active") {
    cfg.buzzerPassive = false;
    buzzer.setPassiveMode(false);
    console.println("[CMD] Mode Buzzer -> ACTIVE (irama pulsa Nokia via HIGH/LOW)");
    printConfigJson();
  } else if (cmd.starts_with("testbuzz ")) {
    std::string arg = cmd.substr(9);
    trimText(arg);
    if (arg == "4s75") {
      buzzerTestActive = true;
      buzzerTestPattern = BuzzerController::PAT_4S_DOD75;
      buzzer.setPattern(buzzerTestPattern);
      console.println("[TEST] Buzzer: 4S DoD 75% (Beep 2x / 2 detik)");
    } else if (arg == "4s85") {
      buzzerTestActive = true;
      buzzerTestPattern = BuzzerController::PAT_4S_DOD85;
      buzzer.setPattern(buzzerTestPattern);
      console.println("[TEST] Buzzer: 4S DoD 85% (Beep 2x / 0.5 detik)");
    } else if (arg == "3s75") {
      buzzerTestActive = true;
      buzzerTestPattern = BuzzerController::PAT_3S_DOD75;
      buzzer.setPattern(buzzerTestPattern);
      console.println("[TEST] Buzzer: 3S DoD 75% (Beep 1x / 2 detik)");
    } else if (arg == "3s85") {
      buzzerTestActive = true;
      buzzerTestPattern = BuzzerController::PAT_3S_DOD85;
      buzzer.setPattern(buzzerTestPattern);
      console.println("[TEST] Buzzer: 3S DoD 85% (Beep 1x / 0.5 detik)");
    } else if (arg == "nokia") {
      buzzerTestActive = true;
      buzzerTestPattern = BuzzerController::PAT_NOKIA;
      buzzer.setPattern(buzzerTestPattern);
      console.println("[TEST] Buzzer: DoD 92% (Dering Nokia 1x -> bunyi menyala panjang)");
    } else if (arg == "off") {
      buzzerTestActive = false;
      buzzerTestPattern = BuzzerController::PAT_SILENT;
      buzzer.setPattern(BuzzerController::PAT_SILENT);
      console.println("[TEST] Mode tes buzzer dimatikan (kembali otomatis BMS).");
    } else {
      console.println("[TEST] Pilih: testbuzz <4s75|4s85|3s75|3s85|nokia|off>");
    }
  } else if (cmd == "rs485 on") {
    if (!requireManualMode()) return;
    cfg.rs485AutoTelemetry = true;
    rs485AutoTelemetry = true;
    console.println("[CMD] RS-485 auto-broadcast -> ON (pastikan tidak bentrok dengan bus Servo)");
    printConfigJson();
  } else if (cmd == "rs485 off") {
    cfg.rs485AutoTelemetry = false;
    rs485AutoTelemetry = false;
    console.println("[CMD] RS-485 auto-broadcast -> OFF");
    printConfigJson();
  } else if (cmd == "rs485 send") {
    rs485SendString(buildJsonTelemetry());
    console.println("[CMD] 1 frame JSON dikirim via MAX485.");
  } else if (cmd == "i2c") {
    runI2cScan();
  } else {
    console.printf("[CMD] Perintah tidak dikenal: '%s'. Ketik 'help'.\n", cmd.c_str());
  }
}

void pollSerialCli() {
  for (int byte; (byte = console.read()) >= 0;) {
    char c = static_cast<char>(byte);
    if (c == '\r' || c == '\n') {
      if (cmdLen > 0) {
        cmdBuf[cmdLen] = '\0';
        processCommand(cmdBuf);
        cmdLen = 0;
      }
    } else if (cmdLen < (sizeof(cmdBuf) - 1)) {
      cmdBuf[cmdLen++] = c;
    }
  }
}

// ============================================================================
// SETUP & LOOP UTAMA
// ============================================================================
static void initializeFirmware() {
  // 1. Amankan seluruh pin kontrol beban ke OFF terlebih dahulu saat boot
  pinMode(PIN_SW_NUC, OUTPUT);
  pinMode(PIN_SW_JETSON, OUTPUT);
  pinMode(PIN_SW_OPENCR, OUTPUT);
  pinMode(PIN_SW_SERVO, OUTPUT);
  setAllLoadsOffImmediate();
  const esp_err_t storage = nvs_flash_init();

  // 2. Pin Power-Valid INA3221 (sudah ada pull-up eksternal R6 10k ke 3V3_esp)
  pinMode(PIN_INA_PV, INPUT_PULLUP);

  // 3. Muat pengaturan dari NVS (atau default pabrik) & inisialisasi Buzzer / RS-485
  loadConfigFromNvs();
  buzzer.begin();
  rs485Begin();

  // 4. Inisialisasi USB console (non-blocking agar tetap berjalan tanpa kabel USB)
  console.begin(115200);
  if (storage != ESP_OK) console.printf("[NVS] Initialization failed: %s\n", esp_err_to_name(storage));
  uint32_t serialWaitStart = millis();
  while (!console && (millis() - serialWaitStart < 1500)) {
    delay(10);
  }

  console.println();
  console.println("============================================================");
  console.printf("  %s v%s - ESP32-S3 SuperMini / ESP32-S3-Zero\n", FW_NAME, FW_VERSION);
  console.printf("  R_shunt: 100 mOhm || 10 mOhm = %.4f mOhm (Max ~18.0 A)\n",
                SHUNT_EFFECTIVE_OHM * 1000.0f);
  console.printf("  Mode Kontrol: %s\n", (cfg.controlMode == CTRL_MANUAL) ? "MANUAL" : "DEFAULT (OTOMATIS)");
  console.println("============================================================");

  // 5. Inisialisasi I2C & INA3221
  startSensorBus(PIN_I2C_SDA, PIN_I2C_SCL);

  if (ina3221.begin(INA3221_DEFAULT_ADDR, true)) {
    console.printf("[OK] INA3221 terdeteksi di alamat I2C 0x%02X\n", ina3221.getAddress());

    // Set nilai shunt paralel (100 mOhm || 10 mOhm = 0.0090909 Ohm)
    ina3221.setShuntResistance(CH_NUC_4S,   CH1_SHUNT_OHM);
    ina3221.setShuntResistance(CH_MCU_3S,   CH2_SHUNT_OHM);
    ina3221.setShuntResistance(CH_SERVO_3S, CH3_SHUNT_OHM);

    ina3221.setCalibration(CH_NUC_4S,   cfg.iGainCh1, CH1_CURRENT_OFFSET_A);
    ina3221.setCalibration(CH_MCU_3S,   cfg.iGainCh2, CH2_CURRENT_OFFSET_A);
    ina3221.setCalibration(CH_SERVO_3S, cfg.iGainCh3, CH3_CURRENT_OFFSET_A);

    applyRuntimeConfigToHardware();

    // Tunggu 1 siklus konversi (16 avg * 3 ch * 2.2 ms ~= 106 ms) sebelum pembacaan awal
    delay(120);
    for (uint8_t ch = 0; ch < 3; ch++) {
      chData[ch] = ina3221.readChannel(ch);
    }
  } else {
    applyRuntimeConfigToHardware();
    console.println("[ERR] INA3221 TIDAK ditemukan di 0x40..0x43! Cek SDA(8)/SCL(9) & 3V3.");
    activeFaults |= FAULT_INA_COMM;
    runI2cScan();
  }

  // 6. Inisialisasi Dual DS18B20 pada GPIO7
  uint8_t tempCount = tempBus.begin();
  console.printf("[INFO] DS18B20 ditemukan pada GPIO%u: %u sensor\n", PIN_ONEWIRE, tempCount);
  for (uint8_t i = 0; i < tempCount; i++) {
    char romHex[20];
    tempBus.getRomHex(i, romHex, sizeof(romHex));
    console.printf("       Sensor T%u ROM: %s\n", i + 1, romHex);
  }

  // 7. Mulai Pre-Start Safety Check 5 detik (MOSFET OFF untuk cek tegangan & short)
  printHelp();
  if (activeFaults == FAULT_NONE) {
    beginPreStartCheck();
  } else {
    systemState = SYS_RUNNING;
    buzzer.chirp(3, 120, 80);
  }

  BroneAp::begin();
  lastSampleMs    = millis();
  lastTelemetryMs = millis();
}

static void stepFirmware() {
  uint32_t now = millis();

  // 1. Proses input perintah console CLI
  pollSerialCli();

  // 2. Update state machine non-blocking DS18B20 & Buzzer
  tempBus.update(TEMP_INTERVAL_MS);
  buzzer.update();

  // 3. Sampling INA3221 & evaluasi pre-check / proteksi BMS pada 10 Hz
  if ((now - lastSampleMs) >= SAMPLE_INTERVAL_MS) {
    float dtHours = static_cast<float>(now - lastSampleMs) / 3600000.0f;
    lastSampleMs = now;
    sampleSensorsAndProtect(now, dtHours);
    publishApSample();
  }

  static uint32_t lastApTelemetryMs = 0;
  if (now - lastApTelemetryMs >= TELEMETRY_INTERVAL_MS) {
    lastApTelemetryMs = now;
    BroneAp::publishTelemetry(buildJsonTelemetry());
  }

  // 4. Cetak telemetri berkala (hanya saat fase RUNNING; fase PRE-CHECK mencetak countdown 1s)
  if (systemState == SYS_RUNNING && streamEnabled && ((now - lastTelemetryMs) >= TELEMETRY_INTERVAL_MS)) {
    lastTelemetryMs = now;
    publishTelemetry();
  }
}

extern "C" void app_main() {
  initializeFirmware();
  for (;;) {
    stepFirmware();
    vTaskDelay(1);
  }
}
