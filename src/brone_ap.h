#pragma once

#include "native_platform.h"
#include "esp_littlefs.h"
#include "esp_http_server.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include <sys/stat.h>
#include <esp_mac.h>
#include <esp_partition.h>
#include <esp_random.h>
#include "bootloader_random.h"
#include <unistd.h>
#include "dashboard_assets.h"

namespace BroneAp {
constexpr uint32_t SampleMs = 100;
constexpr uint32_t DurationMs = 60 * 60 * 1000;
constexpr uint32_t MaxSamples = DurationMs / SampleMs;
constexpr char Partition[] = "brone_log";
constexpr char MountedLogPath[] = "/brone/recording-v1.bin";
constexpr uint32_t SyncIntervalSamples = 8000 / SampleMs;

struct Sample {
  uint32_t uptimeMs;
  uint32_t warnings;
  uint32_t faults;
  float voltage[3];
  float current[3];
  float power[3];
  float depth[2];
  float temperature[2];
  uint8_t source[2];
  uint8_t switches;
  uint8_t flags;
};

struct LogRow {
  uint32_t elapsedMs;
  Sample sample;
};
static_assert(sizeof(LogRow) == 72, "Update log format version if layout changes");

struct Telemetry { char json[900]; };

static QueueHandle_t latestSample;
static QueueHandle_t latestTelemetry;
static SemaphoreHandle_t logMutex;
static httpd_handle_t server;
static FILE *logFile;
static uint32_t sampleCount;
static uint32_t startedAt;
static uint32_t nextSampleAt;
static bool storageReady;
static bool recording;
static bool storageError;

static void publishSample(const Sample &sample) {
  if (latestSample) xQueueOverwrite(latestSample, &sample);
}

static void publishTelemetry(const std::string &json) {
  if (!latestTelemetry || json.length() >= sizeof(Telemetry::json)) return;
  Telemetry packet{};
  memcpy(packet.json, json.data(), json.size());
  xQueueOverwrite(latestTelemetry, &packet);
}

static void networkName(char (&ssid)[20]) {
  uint8_t mac[6]{};
  esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
  snprintf(ssid, sizeof(ssid), "BRONE-%02X%02X%02X",
           static_cast<unsigned>(mac[3]), static_cast<unsigned>(mac[4]), static_cast<unsigned>(mac[5]));
}

static bool validPassword(const std::string &password) {
  return password.size() >= 8 && password.size() <= 63 &&
         std::all_of(password.begin(), password.end(), [](unsigned char c) {
           return c >= 0x20 && c <= 0x7e;
         });
}

static void savePassword(const char *password) {
  if (!validPassword(password)) {
    console.println("[AP] Password must be 8-63 printable ASCII characters.");
    return;
  }
  ConfigStore prefs;
  if (!prefs.begin("brone_ap") || !prefs.putString("password", password)) {
    console.println("[AP] Could not save Wi-Fi password.");
    return;
  }
  console.println("[AP] Password saved. Restart the board to apply it.");
}

static bool credentials(char (&password)[64]) {
  ConfigStore prefs;
  if (!prefs.begin("brone_ap")) return false;
  std::string saved = prefs.getString("password");
  if (!validPassword(saved)) {
    uint32_t randomWords[2];
    bootloader_random_enable();
    esp_fill_random(randomWords, sizeof(randomWords));
    bootloader_random_disable();
    snprintf(password, sizeof(password), "%08lx%08lx",
             static_cast<unsigned long>(randomWords[0]), static_cast<unsigned long>(randomWords[1]));
    return prefs.putString("password", password);
  }
  memcpy(password, saved.c_str(), saved.size() + 1);
  return true;
}

static void printNetwork() {
  char ssid[20];
  networkName(ssid);
  ConfigStore prefs;
  if (prefs.begin("brone_ap", true)) {
    std::string password = prefs.getString("password");
    if (validPassword(password)) {
      console.printf("[AP] SSID: %s | Password: %s | http://192.168.4.1/\n", ssid, password.c_str());
      return;
    }
  }
  console.println("[AP] Wi-Fi credentials unavailable. Retry after the AP has started.");
}

static bool partitionIsBlank() {
  auto *partition = esp_partition_find_first(ESP_PARTITION_TYPE_DATA,
                                               ESP_PARTITION_SUBTYPE_ANY, Partition);
  if (!partition) return false;
  uint8_t bytes[512];
  for (size_t offset = 0; offset < partition->size; offset += sizeof(bytes)) {
    if (esp_partition_read(partition, offset, bytes, sizeof(bytes)) != ESP_OK) return false;
    for (uint8_t byte : bytes) {
      if (byte != 0xff) return false;
    }
    if (offset % 16384 == 0) vTaskDelay(1);
  }
  return true;
}

static bool syncLog() {
  return fflush(logFile) == 0 && fsync(fileno(logFile)) == 0;
}

static void finishRecording() {
  if (!syncLog()) storageError = true;
  if (fclose(logFile) != 0) storageError = true;
  logFile = nullptr;
  recording = false;
  struct stat info{};
  if (stat(MountedLogPath, &info) == 0) sampleCount = info.st_size / sizeof(LogRow);
}

static void recorderTask(void *) {
  for (;;) {
    xSemaphoreTake(logMutex, portMAX_DELAY);
    if (recording) {
      uint32_t now = millis();
      if (now - startedAt >= DurationMs) {
        finishRecording();
      } else if (static_cast<int32_t>(now - nextSampleAt) >= 0) {
        nextSampleAt += (1 + (now - nextSampleAt) / SampleMs) * SampleMs;
        LogRow row{};
        row.elapsedMs = now - startedAt;
        if (xQueuePeek(latestSample, &row.sample, 0) == pdTRUE) {
          if (fwrite(&row, sizeof(row), 1, logFile) != 1) {
            storageError = true;
            finishRecording();
          } else {
            ++sampleCount;
            if (sampleCount >= MaxSamples) finishRecording();
            else if (sampleCount % SyncIntervalSamples == 0 && !syncLog()) {
              storageError = true;
              finishRecording();
            }
          }
        }
      }
    }
    xSemaphoreGive(logMutex);
    vTaskDelay(pdMS_TO_TICKS(10) + 1);
  }
}

static esp_err_t reply(httpd_req_t *req, int code, const char *json) {
  const char *status = "200 OK";
  switch (code) {
    case 403: status = "403 Forbidden"; break;
    case 404: status = "404 Not Found"; break;
    case 409: status = "409 Conflict"; break;
    case 503: status = "503 Service Unavailable"; break;
    case 507: status = "507 Insufficient Storage"; break;
  }
  httpd_resp_set_status(req, status);
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_sendstr(req, json);
}

static esp_err_t reportStatus(httpd_req_t *req, int code = 200) {
  char json[160];
  xSemaphoreTake(logMutex, portMAX_DELAY);
  snprintf(json, sizeof(json),
           "{\"available\":%s,\"recording\":%s,\"samples\":%u,\"limit\":%u,\"sample_ms\":%u,\"error\":%s}",
           storageReady ? "true" : "false", recording ? "true" : "false",
           static_cast<unsigned>(sampleCount), static_cast<unsigned>(MaxSamples),
           static_cast<unsigned>(SampleMs),
           storageError ? "true" : "false");
  xSemaphoreGive(logMutex);
  return reply(req, code, json);
}

static bool allowWrite(httpd_req_t *req) {
  char host[24], marker[4];
  return httpd_req_get_hdr_value_str(req, "Host", host, sizeof(host)) == ESP_OK &&
         (!strcmp(host, "192.168.4.1") || !strcmp(host, "192.168.4.1:80")) &&
         httpd_req_get_hdr_value_str(req, "X-Brone-Recorder", marker, sizeof(marker)) == ESP_OK &&
         !strcmp(marker, "1");
}

static esp_err_t startRecording(httpd_req_t *req) {
  if (!allowWrite(req)) return reply(req, 403, "{\"error\":\"Recorder header required\"}");
  char query[48], value[4];
  const bool replace = httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
                       httpd_query_key_value(query, "replace", value, sizeof(value)) == ESP_OK &&
                       !strcmp(value, "1");
  int code = 200;
  xSemaphoreTake(logMutex, portMAX_DELAY);
  Sample existing;
  if (!storageReady || xQueuePeek(latestSample, &existing, 0) != pdTRUE) {
    code = 503;
  } else if (!recording && sampleCount && !replace) {
    code = 409;
  } else if (!recording) {
    logFile = fopen(MountedLogPath, "wb");
    if (!logFile) {
      storageError = true;
      code = 507;
    } else {
      sampleCount = 0;
      startedAt = nextSampleAt = millis();
      storageError = false;
      recording = true;
    }
  }
  xSemaphoreGive(logMutex);
  return reportStatus(req, code);
}

static esp_err_t stopRecording(httpd_req_t *req) {
  if (!allowWrite(req)) return reply(req, 403, "{\"error\":\"Recorder header required\"}");
  xSemaphoreTake(logMutex, portMAX_DELAY);
  if (recording) finishRecording();
  xSemaphoreGive(logMutex);
  return reportStatus(req);
}

static const char *sourceName(uint8_t source, bool fourCells) {
  if (source == 1) return fourCells ? "BAT_4S" : "BAT_3S";
  if (source == 2) return fourCells ? "PSU_19V" : "PSU_15V";
  return "OFFLINE";
}

static esp_err_t downloadCsv(httpd_req_t *req) {
  xSemaphoreTake(logMutex, portMAX_DELAY);
  bool active = recording;
  xSemaphoreGive(logMutex);
  if (active) return reply(req, 409, "{\"error\":\"Stop recording before downloading\"}");
  if (!storageReady) return reply(req, 503, "{\"error\":\"Storage unavailable\"}");
  struct stat info{};
  if (stat(MountedLogPath, &info) != 0 || info.st_size < sizeof(LogRow)) {
    return reply(req, 404, "{\"error\":\"No recording\"}");
  }
  FILE *input = fopen(MountedLogPath, "rb");
  if (!input) return reply(req, 503, "{\"error\":\"Recording unavailable\"}");

  httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=BRONE-recording.csv");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  httpd_resp_set_type(req, "text/csv; charset=utf-8");
  constexpr char header[] = "elapsed_ms,uptime_ms,state,ctrl_mode,src_4s,ch1_v,ch1_i,ch1_w,dod_4s,"
                            "src_3s,ch2_v,ch2_i,ch2_w,dod_3s,ch3_v,ch3_i,ch3_w,total_w,temp1_c,temp2_c,"
                            "pv,sw_nuc,sw_jet,sw_ocr,sw_srv,warn_mask,fault_mask\r\n";
  esp_err_t result = httpd_resp_send_chunk(req, header, sizeof(header) - 1);
  LogRow row{};
  char batch[1460];
  size_t used = 0;
  while (result == ESP_OK && fread(&row, sizeof(row), 1, input) == 1) {
    const Sample &s = row.sample;
    char line[384];
    int size = snprintf(line, sizeof(line),
        "%lu,%lu,%s,%s,%s,%.3f,%.3f,%.2f,%.1f,%s,%.3f,%.3f,%.2f,%.1f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,"
        "%u,%u,%u,%u,%u,%lu,%lu\r\n",
        static_cast<unsigned long>(row.elapsedMs), static_cast<unsigned long>(s.uptimeMs),
        s.flags & 1 ? "PRE_CHECK" : "RUNNING", s.flags & 2 ? "MANUAL" : "DEFAULT",
        sourceName(s.source[0], true), s.voltage[0], s.current[0], s.power[0], s.depth[0],
        sourceName(s.source[1], false), s.voltage[1], s.current[1], s.power[1], s.depth[1],
        s.voltage[2], s.current[2], s.power[2], s.power[0] + s.power[1] + s.power[2],
        s.temperature[0], s.temperature[1], (s.flags >> 2) & 1u, s.switches & 1u,
        (s.switches >> 1) & 1u, (s.switches >> 2) & 1u, (s.switches >> 3) & 1u,
        static_cast<unsigned long>(s.warnings), static_cast<unsigned long>(s.faults));
    if (size <= 0 || static_cast<size_t>(size) >= sizeof(line)) { result = ESP_FAIL; break; }
    if (used + size > sizeof(batch)) {
      result = httpd_resp_send_chunk(req, batch, used);
      used = 0;
      vTaskDelay(1);
    }
    memcpy(batch + used, line, size);
    used += size;
  }
  if (result == ESP_OK && ferror(input)) result = ESP_FAIL;
  fclose(input);
  if (result == ESP_OK && used) result = httpd_resp_send_chunk(req, batch, used);
  return result == ESP_OK ? httpd_resp_send_chunk(req, nullptr, 0) : result;
}

static esp_err_t asset(httpd_req_t *req, const char *type, const uint8_t *data, size_t len) {
  httpd_resp_set_type(req, type);
  httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
  httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
  return httpd_resp_send(req, reinterpret_cast<const char *>(data), len);
}

static esp_err_t startAccessPoint() {
  char ssid[20], password[64]{};
  networkName(ssid);
  if (!credentials(password)) return ESP_FAIL;
  esp_err_t result = esp_netif_init();
  if (result != ESP_OK) return result;
  result = esp_event_loop_create_default();
  if (result != ESP_OK) return result;
  if (!esp_netif_create_default_wifi_ap()) return ESP_FAIL;
  wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
  result = esp_wifi_init(&init);
  if (result != ESP_OK) return result;
  if ((result = esp_wifi_set_storage(WIFI_STORAGE_RAM)) != ESP_OK) return result;
  if ((result = esp_wifi_set_mode(WIFI_MODE_AP)) != ESP_OK) return result;

  wifi_config_t config{};
  memcpy(config.ap.ssid, ssid, strlen(ssid));
  memcpy(config.ap.password, password, strlen(password));
  config.ap.ssid_len = strlen(ssid);
  config.ap.channel = 1;
  config.ap.max_connection = 4;
  config.ap.authmode = WIFI_AUTH_WPA2_PSK;
  if ((result = esp_wifi_set_config(WIFI_IF_AP, &config)) != ESP_OK) return result;
  if ((result = esp_wifi_start()) != ESP_OK) return result;
  console.printf("[AP] SSID: %s | IP: 192.168.4.1 | Send 'wifi' over USB for password.\n", ssid);
  return ESP_OK;
}

static void webTask(void *) {
  esp_vfs_littlefs_conf_t fs{};
  fs.base_path = "/brone";
  fs.partition_label = Partition;
  storageReady = esp_vfs_littlefs_register(&fs) == ESP_OK;
  if (!storageReady && partitionIsBlank()) {
    fs.format_if_mount_failed = true;
    storageReady = esp_vfs_littlefs_register(&fs) == ESP_OK;
  }
  if (storageReady) {
    struct stat info{};
    if (stat(MountedLogPath, &info) == 0) sampleCount = info.st_size / sizeof(LogRow);
    storageReady = xTaskCreate(recorderTask, "brone-rec", 4096, nullptr, 1, nullptr) == pdPASS;
  }
  console.printf("[AP] Recorder storage: %s\n", storageReady ? "ready" : "unavailable");

  esp_err_t result = startAccessPoint();
  if (result == ESP_OK) {
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.stack_size = 8192;
    config.max_uri_handlers = 12;
    config.lru_purge_enable = true;
    result = httpd_start(&server, &config);
  }
  if (result == ESP_OK) {
    auto index = +[](httpd_req_t *req) { return asset(req, "text/html; charset=utf-8", DashboardIndex, sizeof(DashboardIndex)); };
    const httpd_uri_t routes[] = {
      {.uri = "/", .method = HTTP_GET, .handler = index, .user_ctx = nullptr},
      {.uri = "/index.html", .method = HTTP_GET, .handler = index, .user_ctx = nullptr},
      {.uri = "/style.css", .method = HTTP_GET, .handler = [](httpd_req_t *req) {
        return asset(req, "text/css; charset=utf-8", DashboardCss, sizeof(DashboardCss)); }, .user_ctx = nullptr},
      {.uri = "/app.js", .method = HTTP_GET, .handler = [](httpd_req_t *req) {
        return asset(req, "text/javascript; charset=utf-8", DashboardJs, sizeof(DashboardJs)); }, .user_ctx = nullptr},
      {.uri = "/api/telemetry", .method = HTTP_GET, .handler = [](httpd_req_t *req) {
        Telemetry packet;
        if (xQueuePeek(latestTelemetry, &packet, 0) == pdTRUE) return reply(req, 200, packet.json);
        return reply(req, 503, "{\"error\":\"Waiting for telemetry\"}"); }, .user_ctx = nullptr},
      {.uri = "/api/recording", .method = HTTP_GET, .handler = [](httpd_req_t *req) { return reportStatus(req); }, .user_ctx = nullptr},
      {.uri = "/api/recording/start", .method = HTTP_POST, .handler = startRecording, .user_ctx = nullptr},
      {.uri = "/api/recording/stop", .method = HTTP_POST, .handler = stopRecording, .user_ctx = nullptr},
      {.uri = "/api/recording.csv", .method = HTTP_GET, .handler = downloadCsv, .user_ctx = nullptr},
    };
    for (const auto &route : routes) {
      result = httpd_register_uri_handler(server, &route);
      if (result != ESP_OK) {
        httpd_stop(server);
        break;
      }
    }
  }
  if (result != ESP_OK) console.printf("[AP] Startup failed: %s\n", esp_err_to_name(result));
  vTaskDelete(nullptr);
}

static void begin() {
  latestSample = xQueueCreate(1, sizeof(Sample));
  latestTelemetry = xQueueCreate(1, sizeof(Telemetry));
  logMutex = xSemaphoreCreateMutex();
  if (!latestSample || !latestTelemetry || !logMutex ||
      xTaskCreate(webTask, "brone-http", 8192, nullptr, 1, nullptr) != pdPASS) {
    console.println("[AP] Could not allocate dashboard resources.");
  }
}
}  // namespace BroneAp
