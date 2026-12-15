/**
 * @file ina3221_driver.h
 * @brief Zero-dependency, datasheet-exact register-level I2C driver for TI INA3221.
 *
 * Supports exact floating-point shunt resistance (e.g., 100 mOhm || 10 mOhm = 9.0909 mOhm),
 * per-channel calibration gain/offset, hardware Power-Valid (PV) limits,
 * Warning/Critical shunt alert limits, and automatic I2C address detection (0x40..0x43).
 */

#ifndef INA3221_DRIVER_H
#define INA3221_DRIVER_H

#include "native_platform.h"
#include <math.h>

class INA3221Driver {
public:
  // Register addresses (TI INA3221 Datasheet Table 3)
  static constexpr uint8_t REG_CONFIG          = 0x00;
  static constexpr uint8_t REG_CH1_SHUNT_V     = 0x01;
  static constexpr uint8_t REG_CH1_BUS_V       = 0x02;
  static constexpr uint8_t REG_CH2_SHUNT_V     = 0x03;
  static constexpr uint8_t REG_CH2_BUS_V       = 0x04;
  static constexpr uint8_t REG_CH3_SHUNT_V     = 0x05;
  static constexpr uint8_t REG_CH3_BUS_V       = 0x06;
  static constexpr uint8_t REG_CH1_CRIT_LIMIT  = 0x07;
  static constexpr uint8_t REG_CH1_WARN_LIMIT  = 0x08;
  static constexpr uint8_t REG_CH2_CRIT_LIMIT  = 0x09;
  static constexpr uint8_t REG_CH2_WARN_LIMIT  = 0x0A;
  static constexpr uint8_t REG_CH3_CRIT_LIMIT  = 0x0B;
  static constexpr uint8_t REG_CH3_WARN_LIMIT  = 0x0C;
  static constexpr uint8_t REG_SHUNT_V_SUM     = 0x0D;
  static constexpr uint8_t REG_SHUNT_V_SUM_LIM = 0x0E;
  static constexpr uint8_t REG_MASK_ENABLE     = 0x0F;
  static constexpr uint8_t REG_PV_UPPER_LIMIT  = 0x10;
  static constexpr uint8_t REG_PV_LOWER_LIMIT  = 0x11;
  static constexpr uint8_t REG_MANUFACTURER_ID = 0xFE;
  static constexpr uint8_t REG_DIE_ID          = 0xFF;

  // Expected Device IDs
  static constexpr uint16_t EXPECTED_MANUF_ID  = 0x5449; // "TI"
  static constexpr uint16_t EXPECTED_DIE_ID    = 0x3220; // INA3221

  // LSB constants (TI INA3221 Datasheet)
  static constexpr float SHUNT_LSB_V           = 0.000040f; // 40 uV / LSB
  static constexpr float BUS_LSB_V             = 0.008f;    // 8 mV / LSB
  static constexpr float SHUNT_MAX_V           = 0.1638f;   // +/- 163.8 mV full scale

  // Averaging options (Config Register bits 11..9)
  enum AvgMode : uint16_t {
    AVG_1    = 0 << 9,
    AVG_4    = 1 << 9,
    AVG_16   = 2 << 9,
    AVG_64   = 3 << 9,
    AVG_128  = 4 << 9,
    AVG_256  = 5 << 9,
    AVG_512  = 6 << 9,
    AVG_1024 = 7 << 9
  };

  // Conversion time options (Config Register bits 8..6 and 5..3)
  enum ConvTime : uint16_t {
    CT_140US  = 0,
    CT_204US  = 1,
    CT_332US  = 2,
    CT_588US  = 3,
    CT_1100US = 4,
    CT_2116US = 5,
    CT_4156US = 6,
    CT_8244US = 7
  };

  struct ChannelData {
    float rawBusVoltageV;  // Raw post-Schottky load-side bus voltage (INx-) in Volts
    float busVoltageV;     // Calibrated battery/rail voltage (compensated for Vf + shunt) in Volts
    float shuntVoltageMV;  // Shunt voltage drop (INx+ - INx-) in millivolts
    float sourceVoltageV;  // Input-side voltage before shunt (rawBusV + shuntV) in Volts
    float currentA;        // Calculated current in Amperes
    float powerW;          // Power (busVoltageV * currentA) in Watts
    bool  valid;           // I2C transaction succeeded
  };

  INA3221Driver()
      : _addr(0x40), _connected(false) {
    for (uint8_t i = 0; i < 3; i++) {
      _shuntOhm[i] = 0.100f;
      _gain[i]     = 1.000f;
      _offsetA[i]  = 0.000f;
      _vGain[i]    = 1.000f;
      _vOffsetV[i] = 0.000f;
    }
  }

  /**
   * @brief Initialize INA3221. If autoScan is true, probes preferredAddr first
   *        then checks all valid INA3221 addresses (0x40..0x43).
   */
  bool begin(uint8_t preferredAddr = 0x40, bool autoScan = true) {
    _connected = false;

    if (probeAddress(preferredAddr)) {
      _addr = preferredAddr;
      _connected = true;
    } else if (autoScan) {
      for (uint8_t a = 0x40; a <= 0x43; a++) {
        if (a == preferredAddr) continue;
        if (probeAddress(a)) {
          _addr = a;
          _connected = true;
          break;
        }
      }
    }

    if (!_connected) {
      return false;
    }

    // Soft reset then configure all 3 channels enabled, 16-sample averaging,
    // 588 us bus and 1.1 ms shunt conversions keep the full cycle under 100 ms.
    reset();
    delay(5);
    return configure(true, true, true, AVG_16, CT_588US, CT_1100US);
  }

  bool isConnected() const { return _connected; }
  uint8_t getAddress() const { return _addr; }

  bool reset() {
    return writeRegister(REG_CONFIG, 0x8000);
  }

  bool configure(bool ch1En, bool ch2En, bool ch3En,
                 AvgMode avg = AVG_16,
                 ConvTime busCT = CT_1100US,
                 ConvTime shuntCT = CT_1100US) {
    uint16_t cfg = 0;
    if (ch1En) cfg |= (1U << 14);
    if (ch2En) cfg |= (1U << 13);
    if (ch3En) cfg |= (1U << 12);
    cfg |= static_cast<uint16_t>(avg);
    cfg |= static_cast<uint16_t>(busCT) << 6;
    cfg |= static_cast<uint16_t>(shuntCT) << 3;
    cfg |= 0x0007; // Continuous shunt and bus measurement mode
    return writeRegister(REG_CONFIG, cfg);
  }

  void setShuntResistance(uint8_t ch, float ohms) {
    if (ch < 3 && ohms > 0.0f) {
      _shuntOhm[ch] = ohms;
    }
  }

  float getShuntResistance(uint8_t ch) const {
    return (ch < 3) ? _shuntOhm[ch] : 0.100f;
  }

  void setCalibration(uint8_t ch, float gain, float offsetA) {
    if (ch < 3) {
      _gain[ch]    = gain;
      _offsetA[ch] = offsetA;
    }
  }

  float getCurrentOffset(uint8_t ch) const {
    return (ch < 3) ? _offsetA[ch] : 0.0f;
  }

  void setVoltageCalibration(uint8_t ch, float vGain, float vOffsetV) {
    if (ch < 3) {
      _vGain[ch]    = vGain;
      _vOffsetV[ch] = vOffsetV;
    }
  }

  float getVoltageOffset(uint8_t ch) const {
    return (ch < 3) ? _vOffsetV[ch] : 0.0f;
  }

  float getVoltageGain(uint8_t ch) const {
    return (ch < 3) ? _vGain[ch] : 1.0f;
  }

  /**
   * @brief Configure INA3221 hardware Warning & Critical current limits for a channel.
   */
  bool setCurrentLimits(uint8_t ch, float warningCurrentA, float criticalCurrentA) {
    if (ch >= 3 || !_connected) return false;
    uint8_t regCrit = REG_CH1_CRIT_LIMIT + (ch * 2);
    uint8_t regWarn = REG_CH1_WARN_LIMIT + (ch * 2);

    uint16_t rawWarn = encodeShuntVoltage(warningCurrentA * _shuntOhm[ch]);
    uint16_t rawCrit = encodeShuntVoltage(criticalCurrentA * _shuntOhm[ch]);

    bool ok1 = writeRegister(regWarn, rawWarn);
    bool ok2 = writeRegister(regCrit, rawCrit);
    return ok1 && ok2;
  }

  /**
   * @brief Configure INA3221 hardware Power-Valid (PV) upper and lower bus voltage thresholds.
   */
  bool setPowerValidLimits(float lowerV, float upperV) {
    if (!_connected) return false;
    uint16_t rawLower = encodeBusVoltage(lowerV);
    uint16_t rawUpper = encodeBusVoltage(upperV);
    bool ok1 = writeRegister(REG_PV_LOWER_LIMIT, rawLower);
    bool ok2 = writeRegister(REG_PV_UPPER_LIMIT, rawUpper);
    return ok1 && ok2;
  }

  /**
   * @brief Read raw Mask/Enable register (0x0F) to check PVF, WF1..3, CF1..3, CVRF flags.
   */
  bool readMaskEnable(uint16_t &flags) {
    return readRegister(REG_MASK_ENABLE, flags);
  }

  /**
   * @brief Read bus voltage, shunt voltage, current, and power for a single channel (0..2).
   */
  ChannelData readChannel(uint8_t ch) {
    ChannelData data = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, false};
    if (ch >= 3 || !_connected) return data;

    uint16_t rawShunt = 0;
    uint16_t rawBus   = 0;
    uint8_t regShunt  = REG_CH1_SHUNT_V + (ch * 2);
    uint8_t regBus    = REG_CH1_BUS_V   + (ch * 2);

    if (!readRegister(regShunt, rawShunt) || !readRegister(regBus, rawBus)) {
      return data;
    }

    // Bits 15..3 hold signed 13-bit two's complement value; bits 2..0 are 0.
    // Dividing signed int16_t by 8 extracts bits 15..3 portably without UB.
    int16_t shuntCounts = static_cast<int16_t>(rawShunt) / 8;
    int16_t busCounts   = static_cast<int16_t>(rawBus) / 8;

    float shuntV   = shuntCounts * SHUNT_LSB_V;
    float rawBusV  = busCounts * BUS_LSB_V;

    // Clamp tiny negative bus noise when rail is disconnected
    if (rawBusV < 0.0f) rawBusV = 0.0f;

    float currentA = ((shuntV / _shuntOhm[ch]) * _gain[ch]) - _offsetA[ch];

    // Deadband below 1 LSB noise (~5 mA) to keep idle display clean
    if (fabsf(currentA) < 0.005f) {
      currentA = 0.0f;
    }

    // Apply Schottky diode Vf + shunt drop compensation only when rail is powered
    float calBusV = rawBusV;
    if (rawBusV >= 0.50f) {
      calBusV = ((rawBusV + shuntV) * _vGain[ch]) + _vOffsetV[ch];
      if (calBusV < 0.0f) calBusV = 0.0f;
    }

    data.rawBusVoltageV = rawBusV;
    data.busVoltageV    = calBusV;
    data.shuntVoltageMV = shuntV * 1000.0f;
    data.sourceVoltageV = rawBusV + shuntV;
    data.currentA       = currentA;
    data.powerW         = calBusV * currentA;
    data.valid          = true;
    return data;
  }

  /**
   * @brief Measure and store zero-current offset for all 3 channels (call with loads OFF).
   */
  void calibrateZeroOffset(uint8_t samples = 16) {
    if (!_connected || samples == 0) return;

    float sum[3] = {0.0f, 0.0f, 0.0f};
    uint8_t count[3] = {0, 0, 0};

    // Temporarily clear offsets to measure raw zero-load reading
    for (uint8_t ch = 0; ch < 3; ch++) {
      _offsetA[ch] = 0.0f;
    }

    for (uint8_t s = 0; s < samples; s++) {
      for (uint8_t ch = 0; ch < 3; ch++) {
        uint16_t rawShunt = 0;
        if (readRegister(REG_CH1_SHUNT_V + (ch * 2), rawShunt)) {
          int16_t shuntCounts = static_cast<int16_t>(rawShunt) / 8;
          float rawI = ((shuntCounts * SHUNT_LSB_V) / _shuntOhm[ch]) * _gain[ch];
          sum[ch] += rawI;
          count[ch]++;
        }
      }
      delay(15);
    }

    for (uint8_t ch = 0; ch < 3; ch++) {
      if (count[ch] > 0) {
        _offsetA[ch] = sum[ch] / count[ch];
      }
    }
  }

private:
  i2c_master_dev_handle_t device = nullptr;
  uint8_t  _addr;
  bool     _connected;
  float    _shuntOhm[3];
  float    _gain[3];
  float    _offsetA[3];
  float    _vGain[3];
  float    _vOffsetV[3];

  bool probeAddress(uint8_t addr) {
    uint8_t prevAddr = _addr;
    _addr = addr;
    if (!sensorBus) return false;
    if (device) {
      i2c_master_bus_rm_device(device);
      device = nullptr;
    }
    i2c_device_config_t config{};
    config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    config.device_address = _addr;
    config.scl_speed_hz = I2C_CLOCK_HZ;
    if (i2c_master_bus_add_device(sensorBus, &config, &device) != ESP_OK) return false;
    uint16_t manuf = 0, die = 0;
    bool ok = readRegister(REG_MANUFACTURER_ID, manuf) &&
              readRegister(REG_DIE_ID, die) &&
              (manuf == EXPECTED_MANUF_ID) &&
              (die == EXPECTED_DIE_ID);
    _addr = prevAddr;
    return ok;
  }

  bool writeRegister(uint8_t reg, uint16_t value) {
    const uint8_t bytes[] = {reg, static_cast<uint8_t>(value >> 8), static_cast<uint8_t>(value)};
    return device && i2c_master_transmit(device, bytes, sizeof(bytes), 20) == ESP_OK;
  }

  bool readRegister(uint8_t reg, uint16_t &value) {
    uint8_t bytes[2];
    if (!device || i2c_master_transmit_receive(device, &reg, 1, bytes, sizeof(bytes), 20) != ESP_OK) return false;
    value = (static_cast<uint16_t>(bytes[0]) << 8) | bytes[1];
    return true;
  }
  static uint16_t encodeShuntVoltage(float volts) {
    if (volts > SHUNT_MAX_V)  volts = SHUNT_MAX_V;
    if (volts < -SHUNT_MAX_V) volts = -SHUNT_MAX_V;
    int16_t counts = static_cast<int16_t>(lroundf(volts / SHUNT_LSB_V));
    return static_cast<uint16_t>(static_cast<uint16_t>(counts) << 3);
  }

  static uint16_t encodeBusVoltage(float volts) {
    if (volts < 0.0f)   volts = 0.0f;
    if (volts > 32.76f) volts = 32.76f;
    int16_t counts = static_cast<int16_t>(lroundf(volts / BUS_LSB_V));
    return static_cast<uint16_t>(static_cast<uint16_t>(counts) << 3);
  }
};

#endif // INA3221_DRIVER_H
