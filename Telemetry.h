// Telemetry – najprostsze wysyłanie / odbieranie floatów przez ESP-NOW.
// Ta sama inicjalizacja co w kodzie samolotu i nadajnika (STA, kanał 1, peer bez szyfrowania).
// Dodaj Telemetry.h i Telemetry.cpp do folderu szkicu.
#pragma once
#include <Arduino.h>
#include <initializer_list>

// peerMac – MAC drugiej strony (do kogo wysyłamy). Kanał musi być taki sam po obu stronach.
bool telemetryBegin(const uint8_t peerMac[6], uint8_t channel = 1);

// Wysyła od 1 do 62 floatów w jednej ramce.
bool telemetrySend(const float* values, uint8_t count);

// Wygodnie: telemetrySend({pitch, roll, yaw});
inline bool telemetrySend(std::initializer_list<float> v) {
  return telemetrySend(v.begin(), (uint8_t)v.size());
}

// Jeśli od ostatniego wywołania przyszła nowa ramka: kopiuje floaty do out
// i zwraca ich liczbę. Jeśli nie ma nowych danych, zwraca 0.
uint8_t telemetryGet(float* out, uint8_t maxCount);

// Surowe bajty: len musi być wielokrotnością 4 i <= 248.
bool telemetrySendBytes(const void* data, uint8_t len);
// Jak telemetryGet, ale w bajtach. Zwraca długość ramki albo 0.
uint8_t telemetryGetBytes(void* out, uint8_t maxBytes);
