/**
 * @file config.h
 * @brief Hardware pinout, shunt calibration, and BMS protection parameters
 *        for Board Robot BRONE V2 (Rev 1.1) with ESP32-S3 SuperMini / ESP32-S3-Zero.
 *
 * Pin mapping verified directly from:
 *   board_BMS/Robot/Board_Robot_V2/Board_Robot_V2/Board_Robot_V2.kicad_sch
 *   board_BMS/Robot/Board_Robot_V2/Board_Robot_V2/Board_Robot_V2.kicad_pcb
 */

#ifndef BMS_BRONE_CONFIG_H
#define BMS_BRONE_CONFIG_H

#include "native_platform.h"

// ============================================================================
// 1. FIRMWARE METADATA & FEATURE FLAGS
// ============================================================================
#define FW_NAME                         "BMS_BRONE_V2"
#define FW_VERSION                      "1.3.0"

// Mode reload saat baterai dipasang kembali setelah cutoff DoD 92%:
//   false = Soft-reload penuh (matikan MOSFET -> reset state -> 5s pre-check -> soft-start)
//           tanpa memutus port USB Serial Monitor ESP32-S3
//   true  = Hard reboot MCU menggunakan ESP.restart()
#define RELOAD_USE_HARD_RESTART         false

// Enable automatic fault cutoff (OCP / UVP / OVP / OTP).
// Can also be toggled at runtime via Serial command: "prot on" / "prot off"
#define BMS_AUTO_PROTECTION_DEFAULT     true

// Auto power-on loads sequentially after boot (only for rails with valid source)
#define BMS_AUTO_POWER_ON_AT_BOOT       true

// Buzzer type:
//   true  = Passive piezo buzzer (memainkan melodi asli Dering Nokia via tone())
//   false = Active buzzer (memainkan irama Dering Nokia klasik via HIGH/LOW)
// Bisa juga diganti langsung saat runtime via Serial CLI: "buzz passive" / "buzz active"
#define BUZZER_IS_PASSIVE               true
#define BUZZER_PASSIVE_FREQ_HZ          2700

// RS-485 Telemetry:
// NOTE: On Board Robot BRONE V2, MAX485 (D+/D-) is shared with CON_Servo_1 & CON_Servo_2
// (Dynamixel XM530 RS-485 bus). Keep auto-broadcast OFF by default to prevent bus
// collisions with Dynamixel packets. Use Serial CLI "rs485 on" or "rs485 send" if needed.
#define RS485_AUTO_TELEMETRY_DEFAULT    false
#define RS485_BAUDRATE                  115200   // Adjust to match your RS-485 / Dynamixel bus

// ============================================================================
// 2. ESP32-S3 SUPERMINI / ESP32-S3-ZERO PIN MAPPING (Board Robot BRONE V2)
// ============================================================================
// Buzzer (BZ1)
constexpr uint8_t PIN_BUZZER          = 1;   // GPIO1  -> BZ1

// Load Switch Control Outputs (via J13..J16 manual override switches, Active HIGH)
constexpr uint8_t PIN_SW_NUC          = 2;   // GPIO2  -> Sgn_Mk_NUC    (J13 -> J25)
constexpr uint8_t PIN_SW_JETSON       = 3;   // GPIO3  -> Sgn_Mk_Jetson (J14 -> J26)
constexpr uint8_t PIN_SW_OPENCR       = 5;   // GPIO5  -> Sgn_Mk_OpenCR (J15 -> J27)
constexpr uint8_t PIN_SW_SERVO        = 6;   // GPIO6  -> Sgn_Mk_Servo  (J16 -> J28)

// INA3221 Power-Valid Alert Input (Open-drain, 10k pull-up R6 to 3V3_esp)
constexpr uint8_t PIN_INA_PV          = 4;   // GPIO4  <- U2 INA3221 PV

// Temperature Sensors: 2x DS18B20 (U3, U4) on shared 1-Wire bus
// Hardware note: Board_Robot_V2 has no external pull-up on 1_wire; internal
// INPUT_PULLUP is enabled in firmware, and a 4.7k external pull-up to 3V3 is recommended.
constexpr uint8_t PIN_ONEWIRE         = 7;   // GPIO7  <-> U3 & U4 DS18B20 DQ

// I2C Bus to INA3221 (U2)
constexpr uint8_t PIN_I2C_SDA         = 8;   // GPIO8  <-> U2 INA3221 SDA
constexpr uint8_t PIN_I2C_SCL         = 9;   // GPIO9  ->  U2 INA3221 SCL
constexpr uint32_t I2C_CLOCK_HZ       = 400000;

// RS-485 Transceiver MAX485 (U6)
constexpr uint8_t PIN_RS485_TX        = 10;  // GPIO10 -> U6 DI
constexpr uint8_t PIN_RS485_RX        = 11;  // GPIO11 <- U6 RO (via R1 1k / R2 2k divider -> 3.33V)
constexpr uint8_t PIN_RS485_DE_RE     = 12;  // GPIO12 -> U6 DE & RE (HIGH=TX, LOW=RX)

// Load switch logic polarity
constexpr uint8_t LOAD_ON_LEVEL       = HIGH;
constexpr uint8_t LOAD_OFF_LEVEL      = LOW;

// ============================================================================
// 3. INA3221 CONFIGURATION & PARALLEL SHUNT RESISTOR CALCULATION
// ============================================================================
// INA3221 default address when A0 -> GND is 0x40 (driver auto-scans 0x40..0x43)
constexpr uint8_t INA3221_DEFAULT_ADDR = 0x40;

// Hardware Shunt Configuration:
//   Built-in module shunt : R100 = 100 mOhm = 0.100 Ohm
//   Added parallel shunt  : R01  =  10 mOhm = 0.010 Ohm
//   Effective R_shunt     : (0.100 * 0.010) / (0.100 + 0.010) = 1/110 Ohm ~= 0.009090909 Ohm
//   Max measurable current: 163.8 mV / 0.009090909 Ohm ~= 18.018 A (4.4 mA/LSB)
constexpr float SHUNT_DEFAULT_OHM      = 0.100f;
constexpr float SHUNT_PARALLEL_OHM     = 0.010f;
constexpr float SHUNT_EFFECTIVE_OHM    = (SHUNT_DEFAULT_OHM * SHUNT_PARALLEL_OHM) /
                                         (SHUNT_DEFAULT_OHM + SHUNT_PARALLEL_OHM);

// Per-channel shunt resistance (edit individually if fine-calibrated with a clamp meter)
constexpr float CH1_SHUNT_OHM          = SHUNT_EFFECTIVE_OHM;  // NUC (4S)
constexpr float CH2_SHUNT_OHM          = SHUNT_EFFECTIVE_OHM;  // MCU: Jetson + OpenCR (3S)
constexpr float CH3_SHUNT_OHM          = SHUNT_EFFECTIVE_OHM;  // Servo (3S)

// Optional fine-tuning calibration multipliers & zero-current offsets (measured at 0A load)
constexpr float CH1_CURRENT_GAIN       = 1.000f;
constexpr float CH2_CURRENT_GAIN       = 1.000f;
constexpr float CH3_CURRENT_GAIN       = 1.000f;

constexpr float CH1_CURRENT_OFFSET_A   = 0.000f;
constexpr float CH2_CURRENT_OFFSET_A   = 0.000f;
constexpr float CH3_CURRENT_OFFSET_A   = 0.000f;

// Kompensasi drop tegangan dioda Schottky seri sebelum INA3221:
//   - CH1 (4S) melewati D1 (Schottky_4S_NUC, 1 anoda)      : 16.635 - 16.248 = +0.387 V
//   - CH2/CH3 (3S) melewati D4 (Schottky_3S_MCU, 2 anoda)  : 11.777 - 11.464 = +0.313 V
// Offset otomatis tidak diterapkan jika rail terputus (rawBusV < 0.50 V).
constexpr float CH1_VOLTAGE_GAIN       = 1.000f;
constexpr float CH2_VOLTAGE_GAIN       = 1.000f;
constexpr float CH3_VOLTAGE_GAIN       = 1.000f;

constexpr float CH1_VOLTAGE_OFFSET_V   = 0.387f;  // Kompensasi Vf D1 (4S NUC)
constexpr float CH2_VOLTAGE_OFFSET_V   = 0.313f;  // Kompensasi Vf D4 (3S MCU)
constexpr float CH3_VOLTAGE_OFFSET_V   = 0.313f;  // Kompensasi Vf D4 (3S Servo)

// INA3221 Channel indices (0-based internally, CH1..CH3 on silkscreen)
constexpr uint8_t CH_NUC_4S            = 0;  // VIN1+ / VIN1- (NUC_power_4S -> Load_NUC_power_4S)
constexpr uint8_t CH_MCU_3S            = 1;  // VIN2+ / VIN2- (MCU_servo_power_3S -> Load_MCU_power_3S)
constexpr uint8_t CH_SERVO_3S          = 2;  // VIN3+ / VIN3- (MCU_servo_power_3S -> Load_servo_power_3S)

// ============================================================================
// 4. VOLTAGE, CURRENT & TEMPERATURE PROTECTION THRESHOLDS
// ============================================================================
// Minimum voltage to consider a power rail physically connected (avoids false UVP on USB-only test)
constexpr float RAIL_PRESENT_MIN_V     = 3.00f;

// --- Ambang DoD (Depth of Discharge) untuk Buzzer & Cutoff MOSFET ---
// DoD = 100% - SoC% (berlaku untuk Li-ion 4S maupun LiPo 3S)
constexpr float DOD_WARN_STAGE1_PCT    = 75.0f;   // 4S: 2x beep/2s  | 3S: 1x beep/2s
constexpr float DOD_WARN_STAGE2_PCT    = 85.0f;   // 4S: 2x beep/0.5s| 3S: 1x beep/0.5s
constexpr float DOD_CUTOFF_PCT         = 92.0f;   // Dering Nokia + PAKSA MATI Sgn_Mk_X!
constexpr float DOD_HYSTERESIS_PCT     = 2.0f;    // Histeresis keluar warning (73% / 83%)

// --- Pre-Start Safety Check (MOSFET OFF selama 5 detik sebelum aktif) ---
// Jika saat MOSFET OFF terdeteksi arus >= ambang ini, dianggap short / MOSFET bocor
constexpr float PRE_START_SHORT_CURRENT_A = 1.50f;  // Ambang arus abnormal saat MOSFET OFF (A)

// --- Channel 1: 4S Li-ion (12.0–16.8V) / Power Supply 19V (F1 = 12A) ---
constexpr float NUC_4S_WARN_LOW_V      = 14.00f;  // ~3.50 V/cell (~75% DoD Li-ion)
constexpr float NUC_4S_CUTOFF_LOW_V    = 12.60f;  // 3.15 V/cell hard UVP backup (92% DoD ~= 13.04 V)
constexpr float NUC_4S_RECOVERY_V      = 13.80f;  // Hysteresis recovery voltage
constexpr float NUC_4S_PSU_MIN_V       = 17.50f;  // >= 17.5V (di atas 4S penuh 16.8V) -> Power Supply 19V
constexpr float NUC_4S_PSU_MAX_V       = 20.50f;  // Batas atas normal Power Supply 19V
constexpr float NUC_4S_OVP_CUTOFF_V    = 21.00f;  // OVP cutoff di atas Power Supply 19V
constexpr float NUC_WARN_CURRENT_A     = 10.00f;  // Warning current (Fuse F1 = 12A)
constexpr float NUC_CUTOFF_CURRENT_A   = 11.50f;  // OCP cutoff before 12A fuse blows

// --- Channel 2: 3S LiPo (9.6–12.6V) / Power Supply 15V -> Jetson (F2=8A) + OpenCR (F3=8A) ---
// --- Channel 3: 3S LiPo (9.6–12.6V) / Power Supply 15V -> Servo XM530 (F4=15A) ---
constexpr float BAT_3S_WARN_LOW_V      = 10.50f;  // ~3.50 V/cell low battery warning
constexpr float BAT_3S_CUTOFF_LOW_V    = 9.75f;   // 3.25 V/cell hard UVP backup (92% DoD ~= 10.56 V)
constexpr float BAT_3S_RECOVERY_V      = 10.35f;  // Hysteresis recovery voltage
constexpr float BAT_3S_PSU_MIN_V       = 13.50f;  // >= 13.5V (di atas 3S penuh 12.6V) -> Power Supply 15V
constexpr float BAT_3S_PSU_MAX_V       = 16.20f;  // Batas atas normal Power Supply 15V
constexpr float BAT_3S_OVP_CUTOFF_V    = 16.50f;  // OVP cutoff di atas Power Supply 15V

constexpr float MCU_WARN_CURRENT_A     = 11.00f;  // Warning current for combined Jetson+OpenCR rail
constexpr float MCU_CUTOFF_CURRENT_A   = 14.00f;  // OCP cutoff (2x 8A branch fuses, max shunt ~18A)

constexpr float SERVO_WARN_CURRENT_A   = 12.50f;  // Warning current (Fuse F4 = 15A)
constexpr float SERVO_CUTOFF_CURRENT_A = 14.50f;  // OCP cutoff before 15A fuse blows

// INA3221 Hardware Power-Valid (PV pin on GPIO4) Limits
// Applies to all enabled channels simultaneously, so set based on the lower (3S) bus:
constexpr float INA_PV_UPPER_LIMIT_V   = 10.40f;  // PV goes HIGH when all enabled rails > 10.4V
constexpr float INA_PV_LOWER_LIMIT_V   = 9.75f;   // PV goes LOW if any enabled rail < 9.75V

// --- Temperature Limits (DS18B20 U3 & U4) ---
constexpr float TEMP_WARN_C            = 55.0f;   // Thermal warning threshold (°C)
constexpr float TEMP_CUTOFF_C          = 70.0f;   // Thermal OTP cutoff (°C)
constexpr float TEMP_RECOVERY_C        = 60.0f;   // Hysteresis recovery (°C)

// ============================================================================
// 5. TIMING CONSTANTS (milliseconds)
// ============================================================================
constexpr uint32_t PRE_START_CHECK_MS        = 5000;  // Delay 5 detik cek tegangan & short sebelum MOSFET ON
constexpr uint32_t SAMPLE_INTERVAL_MS        = 100;   // 10 Hz INA3221 sampling & protection check
constexpr uint32_t TELEMETRY_INTERVAL_MS     = 500;   // 2 Hz console tables and RS-485 telemetry
constexpr uint32_t TEMP_INTERVAL_MS          = 1000;  // 1 Hz DS18B20 temperature update
constexpr uint32_t BOOT_STAGGER_DELAY_MS     = 250;   // Delay between turning on each load at boot

// Fault debounce times (prevents false trips from motor/capacitor inrush spikes)
constexpr uint32_t PRE_SHORT_DEBOUNCE_MS     = 200;   // Arus abnormal saat MOSFET OFF selama 200 ms -> SHORT
constexpr uint32_t OCP_DEBOUNCE_MS           = 300;   // Sustained over-current for 300 ms
constexpr uint32_t UVP_DEBOUNCE_MS           = 1500;  // Sustained under-voltage for 1.5 s
constexpr uint32_t DOD_CUTOFF_DEBOUNCE_MS    = 1500;  // Sustained DoD >= 92% for 1.5 s before MOSFET cutoff
constexpr uint32_t OVP_DEBOUNCE_MS           = 300;   // Sustained over-voltage for 300 ms
constexpr uint32_t OTP_DEBOUNCE_MS           = 2000;  // Sustained over-temperature for 2.0 s
constexpr uint32_t UNPLUG_DEBOUNCE_MS        = 400;   // Debounce deteksi baterai dicabut setelah DoD 92%
constexpr uint32_t RECONNECT_DEBOUNCE_MS     = 400;   // Debounce deteksi baterai dipasang lagi -> reload sistem

// ============================================================================
// 6. SHARED ENUM TYPES (dideklarasikan di header agar aman dari Arduino IDE prototype generator)
// ============================================================================
enum PowerSourceType : uint8_t {
  SRC_OFFLINE = 0,
  SRC_BATTERY = 1,
  SRC_PSU     = 2
};

enum SystemState : uint8_t {
  SYS_PRE_START = 0,  // Delay 5 detik cek tegangan & short saat MOSFET OFF
  SYS_RUNNING   = 1   // Operasi BMS normal
};

enum BmsControlMode : uint8_t {
  CTRL_DEFAULT = 0,   // Mode Default (Otomatis Bawaan BMS)
  CTRL_MANUAL  = 1    // Mode Pengaturan Manual oleh User
};

struct RuntimeConfig {
  BmsControlMode controlMode;
  bool           protectionEnabled;
  bool           buzzerPassive;
  bool           buzzerMuted;
  bool           rs485AutoTelemetry;
  uint32_t       preStartMs;
  float          preShortA;
  float          dodWarn1;
  float          dodWarn2;
  float          dodCutoff;
  float          ocpNucA;
  float          ocpMcuA;
  float          ocpSrvA;
  float          ovp4sV;
  float          ovp3sV;
  float          psu4sMinV;
  float          psu3sMinV;
  float          tempWarnC;
  float          tempCutoffC;
  float          vOffCh1;
  float          vOffCh2;
  float          vOffCh3;
  float          iGainCh1;
  float          iGainCh2;
  float          iGainCh3;

  void setFactoryDefaults() {
    controlMode        = CTRL_DEFAULT;
    protectionEnabled  = BMS_AUTO_PROTECTION_DEFAULT;
    buzzerPassive      = BUZZER_IS_PASSIVE;
    buzzerMuted        = false;
    rs485AutoTelemetry = RS485_AUTO_TELEMETRY_DEFAULT;
    preStartMs         = PRE_START_CHECK_MS;
    preShortA          = PRE_START_SHORT_CURRENT_A;
    dodWarn1           = DOD_WARN_STAGE1_PCT;
    dodWarn2           = DOD_WARN_STAGE2_PCT;
    dodCutoff          = DOD_CUTOFF_PCT;
    ocpNucA            = NUC_CUTOFF_CURRENT_A;
    ocpMcuA            = MCU_CUTOFF_CURRENT_A;
    ocpSrvA            = SERVO_CUTOFF_CURRENT_A;
    ovp4sV             = NUC_4S_OVP_CUTOFF_V;
    ovp3sV             = BAT_3S_OVP_CUTOFF_V;
    psu4sMinV          = NUC_4S_PSU_MIN_V;
    psu3sMinV          = BAT_3S_PSU_MIN_V;
    tempWarnC          = TEMP_WARN_C;
    tempCutoffC        = TEMP_CUTOFF_C;
    vOffCh1            = CH1_VOLTAGE_OFFSET_V;
    vOffCh2            = CH2_VOLTAGE_OFFSET_V;
    vOffCh3            = CH3_VOLTAGE_OFFSET_V;
    iGainCh1           = CH1_CURRENT_GAIN;
    iGainCh2           = CH2_CURRENT_GAIN;
    iGainCh3           = CH3_CURRENT_GAIN;
  }

  void setDefaultThresholdsOnly() {
    protectionEnabled  = BMS_AUTO_PROTECTION_DEFAULT;
    preStartMs         = PRE_START_CHECK_MS;
    preShortA          = PRE_START_SHORT_CURRENT_A;
    dodWarn1           = DOD_WARN_STAGE1_PCT;
    dodWarn2           = DOD_WARN_STAGE2_PCT;
    dodCutoff          = DOD_CUTOFF_PCT;
    ocpNucA            = NUC_CUTOFF_CURRENT_A;
    ocpMcuA            = MCU_CUTOFF_CURRENT_A;
    ocpSrvA            = SERVO_CUTOFF_CURRENT_A;
    ovp4sV             = NUC_4S_OVP_CUTOFF_V;
    ovp3sV             = BAT_3S_OVP_CUTOFF_V;
    psu4sMinV          = NUC_4S_PSU_MIN_V;
    psu3sMinV          = BAT_3S_PSU_MIN_V;
    tempWarnC          = TEMP_WARN_C;
    tempCutoffC        = TEMP_CUTOFF_C;
  }
};

#endif // BMS_BRONE_CONFIG_H
