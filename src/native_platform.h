#pragma once

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <fcntl.h>
#include <unistd.h>
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "hal/usb_serial_jtag_ll.h"
#include "esp_rom_sys.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"

inline uint32_t millis() { return esp_timer_get_time() / 1000; }
inline void delay(uint32_t ms) { vTaskDelay(pdMS_TO_TICKS(ms) + 1); }
inline void delayMicroseconds(uint32_t us) { esp_rom_delay_us(us); }
constexpr int LOW = 0, HIGH = 1;
constexpr int INPUT = 0, OUTPUT = 1, INPUT_PULLUP = 2;
inline void pinMode(uint8_t pin, int mode) {
  const auto gpio = static_cast<gpio_num_t>(pin);
  gpio_set_direction(gpio, mode == OUTPUT ? GPIO_MODE_OUTPUT : GPIO_MODE_INPUT);
  gpio_set_pull_mode(gpio, mode == INPUT_PULLUP ? GPIO_PULLUP_ONLY : GPIO_FLOATING);
}
inline void digitalWrite(uint8_t pin, int value) { gpio_set_level(static_cast<gpio_num_t>(pin), value); }
inline int digitalRead(uint8_t pin) { return gpio_get_level(static_cast<gpio_num_t>(pin)); }

class UsbConsole {
 public:
  void begin(unsigned) {
    if (usb_serial_jtag_vfs_register() == ESP_OK) {
      fd = open("/dev/usbserjtag", O_RDWR | O_NONBLOCK);
    }
  }
  explicit operator bool() const { return fd >= 0 && usb_serial_jtag_is_connected(); }
  int read() {
    uint8_t byte;
    return usb_serial_jtag_ll_read_rxfifo(&byte, 1) == 1 ? byte : -1;
  }
  void print(const char *message) {
    if (*this) ::write(fd, message, strlen(message));
  }
  void print(const std::string &message) { print(message.c_str()); }
  void println(const char *message = "") { printf("%s\n", message); }
  template<typename... Args> void printf(const char *format, Args... args) {
    if (!*this) return;
    char buffer[1024];
    snprintf(buffer, sizeof(buffer), format, args...);
    print(buffer);
  }
 private:
  int fd = -1;
};
inline UsbConsole console;

inline void trimText(std::string &text) {
  const size_t first = text.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) { text.clear(); return; }
  text.erase(text.find_last_not_of(" \t\r\n") + 1);
  text.erase(0, first);
}

inline i2c_master_bus_handle_t sensorBus;
inline bool startSensorBus(int sda, int scl) {
  i2c_master_bus_config_t config{};
  config.i2c_port = I2C_NUM_0;
  config.sda_io_num = static_cast<gpio_num_t>(sda);
  config.scl_io_num = static_cast<gpio_num_t>(scl);
  config.clk_source = I2C_CLK_SRC_DEFAULT;
  config.glitch_ignore_cnt = 7;
  return i2c_new_master_bus(&config, &sensorBus) == ESP_OK;
}

// Preserve the existing NVS key formats, including floats stored as blobs.
class ConfigStore {
 public:
  ~ConfigStore() { end(); }
  bool begin(const char *space, bool readOnly = false) {
    return nvs_open(space, readOnly ? NVS_READONLY : NVS_READWRITE, &handle) == ESP_OK;
  }
  void end() { if (handle) { nvs_close(handle); handle = 0; } }
  bool commit() { return nvs_commit(handle) == ESP_OK; }
  void clear() { if (nvs_erase_all(handle) == ESP_OK) commit(); }
  uint8_t getUChar(const char *key, uint8_t fallback) const {
    uint8_t result;
    return nvs_get_u8(handle, key, &result) == ESP_OK ? result : fallback;
  }
  bool getBool(const char *key, bool fallback) const { return getUChar(key, fallback) != 0; }
  uint32_t getULong(const char *key, uint32_t fallback) const {
    uint32_t result;
    return nvs_get_u32(handle, key, &result) == ESP_OK ? result : fallback;
  }
  float getFloat(const char *key, float fallback) const {
    float result;
    size_t length = sizeof(result);
    return nvs_get_blob(handle, key, &result, &length) == ESP_OK && length == sizeof(result) ? result : fallback;
  }
  bool putUChar(const char *key, uint8_t value) { return nvs_set_u8(handle, key, value) == ESP_OK; }
  bool putBool(const char *key, bool value) { return putUChar(key, value); }
  bool putULong(const char *key, uint32_t value) { return nvs_set_u32(handle, key, value) == ESP_OK; }
  bool putFloat(const char *key, float value) { return nvs_set_blob(handle, key, &value, sizeof(value)) == ESP_OK; }
  std::string getString(const char *key) const {
    char value[64];
    size_t length = sizeof(value);
    return nvs_get_str(handle, key, value, &length) == ESP_OK ? std::string(value) : std::string();
  }
  bool putString(const char *key, const char *value) { return nvs_set_str(handle, key, value) == ESP_OK && commit(); }
 private:
  nvs_handle_t handle = 0;
};

inline bool buzzerPwmActive = false;
inline void noTone(uint8_t pin) {
  if (buzzerPwmActive) {
    ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
    gpio_reset_pin(static_cast<gpio_num_t>(pin));
    buzzerPwmActive = false;
  }
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
}
inline void tone(uint8_t pin, unsigned frequency) {
  ledc_timer_config_t timer{};
  timer.speed_mode = LEDC_LOW_SPEED_MODE;
  timer.duty_resolution = LEDC_TIMER_8_BIT;
  timer.timer_num = LEDC_TIMER_0;
  timer.freq_hz = frequency;
  timer.clk_cfg = LEDC_AUTO_CLK;
  if (ledc_timer_config(&timer) != ESP_OK) return;
  ledc_channel_config_t channel{};
  channel.gpio_num = pin;
  channel.speed_mode = LEDC_LOW_SPEED_MODE;
  channel.channel = LEDC_CHANNEL_0;
  channel.timer_sel = LEDC_TIMER_0;
  channel.duty = 128;
  buzzerPwmActive = ledc_channel_config(&channel) == ESP_OK;
}
