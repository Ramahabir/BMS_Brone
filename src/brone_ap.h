#pragma once

#include "native_platform.h"
#include "esp_http_server.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/queue.h"
#include <atomic>
#include <sys/socket.h>
#include <esp_mac.h>
#include <esp_random.h>
#include "bootloader_random.h"
#include "dashboard_assets.h"

namespace BroneAp {
struct Telemetry {
  uint32_t sequence;
  bool usbStream;
  char json[900];
};

static QueueHandle_t latestTelemetry;
static httpd_handle_t server;
static std::atomic<unsigned> streamClients{0};
constexpr unsigned MaxStreamClients = 4;

// A one-slot mailbox shares the newest sample with transport tasks. Nothing is queued for replay.
static void publishTelemetry(const std::string &json, uint32_t sequence, bool usbStream) {
  if (!latestTelemetry || json.length() >= sizeof(Telemetry::json)) return;
  Telemetry packet{.sequence = sequence, .usbStream = usbStream, .json = {}};
  memcpy(packet.json, json.data(), json.size());
  xQueueOverwrite(latestTelemetry, &packet);
}

static bool readTelemetry(Telemetry &packet) {
  return latestTelemetry && xQueuePeek(latestTelemetry, &packet, 0) == pdTRUE;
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

static void telemetryStreamTask(void *context) {
  auto *req = static_cast<httpd_req_t *>(context);
  const int socket = httpd_req_to_sockfd(req);
  httpd_resp_set_type(req, "text/event-stream");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  constexpr char connected[] = ": connected\n\n";
  esp_err_t result = httpd_resp_send_chunk(req, connected, sizeof(connected) - 1);
  uint32_t lastSequence = 0;
  bool sent = false;
  uint32_t lastSentAt = millis();
  while (result == ESP_OK) {
    Telemetry packet;
    if (readTelemetry(packet) && (!sent || packet.sequence != lastSequence)) {
      char event[sizeof(packet.json) + 8];
      // The JSON telemetry already ends with a newline. Add one to terminate the event.
      const int size = snprintf(event, sizeof(event), "data: %s\n", packet.json);
      result = httpd_resp_send_chunk(req, event, size);
      lastSequence = packet.sequence;
      lastSentAt = millis();
      sent = true;
    } else if (millis() - lastSentAt >= 1000) {
      result = httpd_resp_send_chunk(req, connected, sizeof(connected) - 1);
      lastSentAt = millis();
    }
    if (result == ESP_OK) vTaskDelay(pdMS_TO_TICKS(10) + 1);
  }
  // Unblock the server's socket handling before handing the session back.
  shutdown(socket, SHUT_RDWR);
  httpd_req_async_handler_complete(req);
  --streamClients;
  vTaskDelete(nullptr);
}

static esp_err_t streamTelemetry(httpd_req_t *req) {
  if (streamClients >= MaxStreamClients) {
    httpd_resp_set_status(req, "503 Service Unavailable");
    return httpd_resp_sendstr(req, "Telemetry stream limit reached");
  }
  httpd_req_t *stream;
  if (httpd_req_async_handler_begin(req, &stream) != ESP_OK) {
    return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Could not start telemetry stream");
  }
  ++streamClients;
  if (xTaskCreate(telemetryStreamTask, "brone-sse", 4096, stream, 1, nullptr) != pdPASS) {
    --streamClients;
    httpd_req_async_handler_complete(stream);
    return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Could not start telemetry stream");
  }
  return ESP_OK;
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
  esp_err_t result = startAccessPoint();
  if (result == ESP_OK) {
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.stack_size = 8192;
    config.send_wait_timeout = 2;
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
        httpd_resp_set_type(req, "application/json");
        httpd_resp_set_hdr(req, "Cache-Control", "no-store");
        if (readTelemetry(packet)) return httpd_resp_sendstr(req, packet.json);
        httpd_resp_set_status(req, "503 Service Unavailable");
        return httpd_resp_sendstr(req, "{\"error\":\"Waiting for telemetry\"}"); }, .user_ctx = nullptr},
      {.uri = "/api/stream", .method = HTTP_GET, .handler = streamTelemetry, .user_ctx = nullptr},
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
  latestTelemetry = xQueueCreate(1, sizeof(Telemetry));
  if (!latestTelemetry ||
      xTaskCreate(webTask, "brone-http", 8192, nullptr, 1, nullptr) != pdPASS) {
    console.println("[AP] Could not allocate dashboard resources.");
  }
}
}  // namespace BroneAp
