#include "Telemetry.h"
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <string.h>

static const uint8_t MAX_FLOATS = 62;   // 62 * 4 B = 248 B (limit ESP-NOW to 250 B)

static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static float rxValues[MAX_FLOATS];
static uint8_t rxCount = 0;
static bool rxNew = false;
static uint8_t peerAddr[6];

static void handleRx(const uint8_t* data, int len) {
  if (len <= 0 || len % 4 != 0 || len > MAX_FLOATS * 4) return;
  portENTER_CRITICAL(&mux);
  memcpy(rxValues, data, len);
  rxCount = len / 4;
  rxNew = true;
  portEXIT_CRITICAL(&mux);
}

// Różne sygnatury callbacku odbioru w arduino-esp32 2.x i 3.x
#if ESP_ARDUINO_VERSION_MAJOR >= 3
static void onReceive(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  handleRx(data, len);
}
#else
static void onReceive(const uint8_t* mac, const uint8_t* data, int len) {
  handleRx(data, len);
}
#endif

bool telemetryBegin(const uint8_t peerMac[6], uint8_t channel) {
  memcpy(peerAddr, peerMac, 6);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) return false;
  esp_now_register_recv_cb(onReceive);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, peerMac, 6);
  peer.channel = channel;
  peer.encrypt = false;
  esp_err_t r = esp_now_add_peer(&peer);
  return (r == ESP_OK || r == ESP_ERR_ESPNOW_EXIST);
}

bool telemetrySend(const float* values, uint8_t count) {
  if (count == 0 || count > MAX_FLOATS) return false;
  return esp_now_send(peerAddr, (const uint8_t*)values, count * sizeof(float)) == ESP_OK;
}

uint8_t telemetryGet(float* out, uint8_t maxCount) {
  uint8_t n = 0;
  portENTER_CRITICAL(&mux);
  if (rxNew) {
    n = rxCount < maxCount ? rxCount : maxCount;
    memcpy(out, rxValues, n * sizeof(float));
    rxNew = false;
  }
  portEXIT_CRITICAL(&mux);
  return n;
}

bool telemetrySendBytes(const void* data, uint8_t len) {
  if (len == 0 || len > MAX_FLOATS * 4 || len % 4 != 0) return false;
  return esp_now_send(peerAddr, (const uint8_t*)data, len) == ESP_OK;
}

uint8_t telemetryGetBytes(void* out, uint8_t maxBytes) {
  uint8_t n = 0;
  portENTER_CRITICAL(&mux);
  if (rxNew) {
    n = (rxCount * 4 < maxBytes) ? rxCount * 4 : maxBytes;
    memcpy(out, rxValues, n);
    rxNew = false;
  }
  portEXIT_CRITICAL(&mux);
  return n;
}