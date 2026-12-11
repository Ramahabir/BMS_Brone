/**
 * @file ds18b20_driver.h
 * @brief Non-blocking multi-sensor DS18B20 temperature driver for ESP32-S3.
 *
 * Supports Board Robot BRONE V2's dual DS18B20 sensors (U3 & U4) on GPIO7 (1_wire).
 * By default uses a self-contained 1-Wire engine with AN187 ROM search and CRC-8
 * verification so zero third-party Arduino libraries are required.
 */

#ifndef DS18B20_DRIVER_H
#define DS18B20_DRIVER_H

#include "native_platform.h"
#include <math.h>
#include "config.h"


class DS18B20Bus {
public:
  static constexpr uint8_t MAX_SENSORS = 4;
  static constexpr uint32_t CONVERSION_TIME_MS = 760; // 12-bit DS18B20 conversion max 750 ms

  explicit DS18B20Bus(uint8_t pin)
      : _pin(pin),
        _sensorCount(0),
        _converting(false),
        _convStartMs(0)
  {
    for (uint8_t i = 0; i < MAX_SENSORS; i++) {
      _tempC[i] = NAN;
      _valid[i] = false;
      memset(_roms[i], 0, 8);
    }
  }

  /**
   * @brief Scan the 1-Wire bus for DS18B20 sensors (family code 0x28).
   * @return Number of DS18B20 sensors discovered.
   */
  uint8_t begin() {
    _sensorCount = 0;
    _converting  = false;

    pinMode(_pin, INPUT_PULLUP);
    delay(10);
    searchRoms();
    // Kick off first conversion immediately
    if (_sensorCount > 0) {
      startConversion();
    }
    return _sensorCount;
  }

  /**
   * @brief Non-blocking state machine: call periodically from loop().
   *        Starts a new conversion every intervalMs and reads results after 760 ms.
   */
  void update(uint32_t intervalMs = 1000) {
    if (_sensorCount == 0) return;

    uint32_t now = millis();
    if (_converting) {
      if ((now - _convStartMs) >= CONVERSION_TIME_MS) {
        readAllScratchpads();
        _converting = false;
        _lastDoneMs = now;
      }
    } else {
      if ((now - _lastDoneMs) >= intervalMs) {
        startConversion();
      }
    }
  }

  uint8_t getSensorCount() const { return _sensorCount; }

  bool isSensorValid(uint8_t idx) const {
    return (idx < _sensorCount) && _valid[idx] && !isnan(_tempC[idx]);
  }

  float getTempC(uint8_t idx) const {
    return isSensorValid(idx) ? _tempC[idx] : NAN;
  }

  /**
   * @brief Returns highest valid temperature across all connected sensors (or NAN if none).
   */
  float getMaxTempC() const {
    float maxT = NAN;
    for (uint8_t i = 0; i < _sensorCount; i++) {
      if (isSensorValid(i)) {
        if (isnan(maxT) || _tempC[i] > maxT) {
          maxT = _tempC[i];
        }
      }
    }
    return maxT;
  }

  void getRomHex(uint8_t idx, char *buf, size_t len) const {
    if (idx >= _sensorCount || len < 17) {
      if (len > 0) buf[0] = '\0';
      return;
    }
    snprintf(buf, len, "%02X%02X%02X%02X%02X%02X%02X%02X",
             _roms[idx][0], _roms[idx][1], _roms[idx][2], _roms[idx][3],
             _roms[idx][4], _roms[idx][5], _roms[idx][6], _roms[idx][7]);
  }

private:
  uint8_t  _pin;
  uint8_t  _sensorCount;
  uint8_t  _roms[MAX_SENSORS][8];
  float    _tempC[MAX_SENSORS];
  bool     _valid[MAX_SENSORS];
  bool     _converting;
  uint32_t _convStartMs;
  uint32_t _lastDoneMs = 0;

  portMUX_TYPE _mux = portMUX_INITIALIZER_UNLOCKED;

  // --- Low-level 1-Wire bit-banging (ESP32-S3 critical-section protected) ---
  bool owReset() {
    pinMode(_pin, INPUT_PULLUP);
    uint8_t retries = 125;
    while (!digitalRead(_pin)) {
      if (--retries == 0) return false;
      delayMicroseconds(2);
    }

    portENTER_CRITICAL(&_mux);
    digitalWrite(_pin, LOW);
    pinMode(_pin, OUTPUT);
    portEXIT_CRITICAL(&_mux);

    delayMicroseconds(480);

    portENTER_CRITICAL(&_mux);
    pinMode(_pin, INPUT_PULLUP);
    delayMicroseconds(70);
    bool presence = (digitalRead(_pin) == LOW);
    portEXIT_CRITICAL(&_mux);

    delayMicroseconds(410);
    return presence;
  }

  void owWriteBit(uint8_t v) {
    portENTER_CRITICAL(&_mux);
    if (v & 1) {
      digitalWrite(_pin, LOW);
      pinMode(_pin, OUTPUT);
      delayMicroseconds(4);
      pinMode(_pin, INPUT_PULLUP);
      portEXIT_CRITICAL(&_mux);
      delayMicroseconds(64);
    } else {
      digitalWrite(_pin, LOW);
      pinMode(_pin, OUTPUT);
      delayMicroseconds(60);
      pinMode(_pin, INPUT_PULLUP);
      portEXIT_CRITICAL(&_mux);
      delayMicroseconds(10);
    }
  }

  uint8_t owReadBit() {
    uint8_t r;
    portENTER_CRITICAL(&_mux);
    digitalWrite(_pin, LOW);
    pinMode(_pin, OUTPUT);
    delayMicroseconds(2);
    pinMode(_pin, INPUT_PULLUP);
    delayMicroseconds(8);
    r = digitalRead(_pin) ? 1 : 0;
    portEXIT_CRITICAL(&_mux);
    delayMicroseconds(55);
    return r;
  }

  void owWriteByte(uint8_t v) {
    for (uint8_t mask = 0x01; mask != 0; mask <<= 1) {
      owWriteBit((v & mask) ? 1 : 0);
    }
  }

  uint8_t owReadByte() {
    uint8_t r = 0;
    for (uint8_t mask = 0x01; mask != 0; mask <<= 1) {
      if (owReadBit()) r |= mask;
    }
    return r;
  }

  void owSelect(const uint8_t rom[8]) {
    owWriteByte(0x55); // MATCH ROM
    for (uint8_t i = 0; i < 8; i++) {
      owWriteByte(rom[i]);
    }
  }

  static uint8_t crc8(const uint8_t *addr, uint8_t len) {
    uint8_t crc = 0;
    while (len--) {
      uint8_t inbyte = *addr++;
      for (uint8_t i = 8; i; i--) {
        uint8_t mix = (crc ^ inbyte) & 0x01;
        crc >>= 1;
        if (mix) crc ^= 0x8C;
        inbyte >>= 1;
      }
    }
    return crc;
  }

  // Maxim AN187 1-Wire Search Algorithm
  void searchRoms() {
    uint8_t rom[8] = {0};
    uint8_t lastDiscrepancy = 0;
    bool lastDeviceFlag = false;

    while (!lastDeviceFlag && _sensorCount < MAX_SENSORS) {
      if (!owReset()) break;
      owWriteByte(0xF0); // SEARCH ROM

      uint8_t idBitNumber = 1;
      uint8_t lastZero = 0;
      uint8_t romByteNumber = 0;
      uint8_t romByteMask = 1;
      bool searchFailed = false;

      while (romByteNumber < 8) {
        uint8_t idBit    = owReadBit();
        uint8_t cmpIdBit = owReadBit();

        if (idBit == 1 && cmpIdBit == 1) {
          searchFailed = true;
          break;
        }

        uint8_t searchDirection;
        if (idBit != cmpIdBit) {
          searchDirection = idBit;
        } else {
          if (idBitNumber < lastDiscrepancy) {
            searchDirection = ((rom[romByteNumber] & romByteMask) > 0) ? 1 : 0;
          } else {
            searchDirection = (idBitNumber == lastDiscrepancy) ? 1 : 0;
          }
          if (searchDirection == 0) {
            lastZero = idBitNumber;
          }
        }

        if (searchDirection == 1) {
          rom[romByteNumber] |= romByteMask;
        } else {
          rom[romByteNumber] &= ~romByteMask;
        }

        owWriteBit(searchDirection);
        idBitNumber++;
        romByteMask <<= 1;
        if (romByteMask == 0) {
          romByteNumber++;
          romByteMask = 1;
        }
      }

      if (searchFailed) break;

      lastDiscrepancy = lastZero;
      if (lastDiscrepancy == 0) {
        lastDeviceFlag = true;
      }

      // Accept DS18B20 (family 0x28) with valid CRC-8
      if (rom[0] == 0x28 && crc8(rom, 7) == rom[7]) {
        memcpy(_roms[_sensorCount], rom, 8);
        _sensorCount++;
      }
    }
  }

  void startConversion() {
    if (!owReset()) return;
    owWriteByte(0xCC); // SKIP ROM (broadcast to all DS18B20 on bus)
    owWriteByte(0x44); // CONVERT T
    _converting = true;
    _convStartMs = millis();
  }

  void readAllScratchpads() {
    for (uint8_t i = 0; i < _sensorCount; i++) {
      if (!owReset()) {
        _valid[i] = false;
        continue;
      }
      owSelect(_roms[i]);
      owWriteByte(0xBE); // READ SCRATCHPAD

      uint8_t sp[9];
      for (uint8_t b = 0; b < 9; b++) {
        sp[b] = owReadByte();
      }

      if (crc8(sp, 8) != sp[8]) {
        _valid[i] = false;
        continue;
      }

      int16_t raw = static_cast<int16_t>((sp[1] << 8) | sp[0]);
      float tempC = raw * 0.0625f;

      // Reject unrealistic / power-on glitch readings (-55..+125 C datasheet range)
      if (tempC > -55.0f && tempC < 125.0f && fabsf(tempC - 85.0f) > 0.001f) {
        _tempC[i] = tempC;
        _valid[i] = true;
      } else {
        _valid[i] = false;
      }
    }
  }
};

#endif // DS18B20_DRIVER_H
