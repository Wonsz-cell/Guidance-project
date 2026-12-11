#include <math.h>
#include <ESP32Servo.h>
#include "Telemetry.h"
#include <WiFi.h>
#include <ArduinoOTA.h>
#include "esp_system.h"
#include "PotentiometerReader.h"

RTC_NOINIT_ATTR uint32_t serviceFlag;
const uint32_t SERVICE_MAGIC = 0xA5C3F00D;

const uint8_t odbiornikMAC[6] = { 0x84,0x1F,0xE8,0x47,0x01,0x1C };

// ======================= USTAWIENIA DO ZMIANY (TU) =======================
// Tryb jazdy po starcie. Zmiana wymaga ponownego wgrania kodu.
//   Idle  = serwo na środku
//   Track = odtwarzanie toru (tablicy kątów skrętu) odebranego przez ESP-NOW
// Wartości liczbowe odpowiadają komendom wysyłanym z nadajnika (5 = Track, 0 = Idle).
enum class Mode { Idle = 0, Track = 5 };
const Mode START_MODE = Mode::Idle;


// true  = wypisuj dane na Serial (debug przy kablu)
// false = nic nie wypisuj i w ogóle nie inicjalizuj Serial (jazda bez dostępu do Serial)
#define SERIAL_OUTPUT false

#if SERIAL_OUTPUT
  #define LOG_BEGIN(baud)  Serial.begin(baud)
  #define LOGF(...)        Serial.printf(__VA_ARGS__)
  #define LOGLN(x)         Serial.println(x)
#else
  #define LOG_BEGIN(baud)  ((void)0)
  #define LOGF(...)        ((void)0)
  #define LOGLN(x)         ((void)0)
#endif

// ======================= KONFIGURACJA =======================
#define LOOP_MS           10        // pętla 100 Hz
#define TELEMETRY_MS      100       // telemetria co 100 ms
#define ARM_DELAY_MS      1000      // po tylu ms od startu przyjmujemy komendy i wchodzimy w START_MODE

// --- Serwo ---
#define SERVO_PIN         3
#define SERVO_CENTER      90.0f
#define MAX_SERVO_DEV     80.0f
// +1 / -1: znak skrętu. Sprawdź na stole, w którą stronę skręcają koła,
// i w razie potrzeby zmień na -1.
#define STEER_SIGN        -1.0f

// --- Potencjometr (użyj pinu ADC1, np. 34, 35, 32, 33) ---
#define POT_PIN           0
#define POT_RAW_MIN       1474     // dopasuj do swojego realnego minimum
#define POT_RAW_MAX       2785    // dopasuj do swojego realnego maksimum
#define MAX_ANGLE_MECH    30

PotentiometerReader pot(POT_PIN, POT_RAW_MIN, POT_RAW_MAX);
float potNormVal = 0.0f;          // opcjonalnie: własna zmienna globalna [0.0 .. 1.0]
float wheelAnglePotDeg = 0.0f;

// --- Tor (Track) ---
const float    TRACK_RES   = 0.01f;
const uint16_t TRACK_MAGIC = 0xC7A1;
const uint32_t TRACK_DT_MS = 103;       // "Krok próbek dt" ze strony
int16_t trk[122];                       // kąt skrętu w jednostkach 0.01°
uint8_t trkN = 0;
bool    trkRunning = false;             // true, gdy jedziesz po torze
uint32_t trkStart = 0;
const float SERVO_DEG_PER_WHEEL_DEG = 3.076f;   // przełożenie serwo -> koła

// --- Regulator P kąta skrętu ---
#define POT_SIGN  -1.0f                        // zmień na -1, jeśli potencjometr ma odwrotny znak
const float KP  = 1.0f;                       // [° serwa / ° błędu koła]
const float KFF = SERVO_DEG_PER_WHEEL_DEG;    // feedforward
float wheelTargetDeg = 0.0f;
const uint32_t LEAD_MS = 200;   // wyprzedzenie, do dostrojenia

Servo servo;

// ======================= STAN =======================
Mode actualMode = Mode::Idle;
bool armed = false;
float servoCmd = SERVO_CENTER;          // ostatnia komenda serwa [deg]
uint32_t bootMs = 0, lastLoopMs = 0, lastTelemetryMs = 0;

// ======================= NARZĘDZIA =======================
static inline float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

float trackAngleNow(uint32_t tStart) {
  uint32_t el = millis() - tStart;
  uint8_t i = (el / TRACK_DT_MS) % trkN, j = (i + 1) % trkN;
  float u = (el % TRACK_DT_MS) / (float)TRACK_DT_MS;
  return TRACK_RES * (trk[i] + u * (trk[j] - trk[i]));
}

// Ustawia serwo w stopniach (0..180), z ograniczeniem do zakresu roboczego.
// writeMicroseconds daje rozdzielczość lepszą niż 1 stopień (zakres 1000-2000 us = 0-180 deg).
void setServoAngle(float deg) {
  //deg = clampf(deg, SERVO_CENTER - MAX_SERVO_DEV, SERVO_CENTER + MAX_SERVO_DEV);
  //servo.writeMicroseconds((int)(1000.0f + deg * (1000.0f / 180.0f)));
  servo.write((int)deg);
}


void steerStep(float targetDeg, float ffDeg) {
  float error = targetDeg - wheelAnglePotDeg;
  float u = KFF * ffDeg + KP * error;
  servoCmd = clampf(SERVO_CENTER + STEER_SIGN * u,
                    SERVO_CENTER - MAX_SERVO_DEV, SERVO_CENTER + MAX_SERVO_DEV);
  setServoAngle(servoCmd);
}

// ======================= STEROWANIE =======================
void setMode(Mode m) {
  actualMode = m;
  trkRunning = false;
  switch (m) {
    case Mode::Idle:
      servoCmd = SERVO_CENTER;
      setServoAngle(SERVO_CENTER);
      break;
    case Mode::Track:
      if (trkN == 0) {                                         // brak toru -> zostań w Idle
        actualMode = Mode::Idle;
        servoCmd = SERVO_CENTER;
        setServoAngle(SERVO_CENTER);
        break;
      }
      trkStart = millis();
      trkRunning = true;
      break;
  }
  LOGF("Tryb: %d\n", (int)actualMode);
}

void controlStep() {
  switch (actualMode) {
      case Mode::Idle:
        wheelTargetDeg = 0.0f;
        servoCmd = SERVO_CENTER;
        setServoAngle(servoCmd);
        break;

      case Mode::Track:
        wheelTargetDeg = trackAngleNow(trkStart);                      // teraz
        steerStep(wheelTargetDeg, trackAngleNow(trkStart - LEAD_MS));  // przyszłość
        break;
  }
}

void enterServiceMode() {            // wywołaj z loop()
  serviceFlag = SERVICE_MAGIC;
  setServoAngle(SERVO_CENTER);
  delay(50);
  ESP.restart();
}

void runServiceMode() {              // nie wraca
  servo.attach(SERVO_PIN, 500, 2500);
  setServoAngle(SERVO_CENTER);

  WiFi.mode(WIFI_AP);
  WiFi.softAP("car-ota", "zmien_haslo", 1);   // SSID, hasło (min. 8 znaków), kanał 1
  ArduinoOTA.setPassword("zmien_haslo");

  uint32_t t0 = millis();
  bool started = false;
  ArduinoOTA.onStart([&]() { started = true; });
  ArduinoOTA.onError([&](ota_error_t e) { started = false; t0 = millis(); });  // po błędzie liczymy timeout od nowa
  ArduinoOTA.begin();

  for (;;) {
    ArduinoOTA.handle();
    if (!started && millis() - t0 > 300000) ESP.restart();
    delay(2);
  }
}


void servoCalibrate() {
  enum class CalibState : uint8_t {
    CenterHold,      // środek, pauza 3 s
    StepUpMove,      // skok o 15° w górę (min -> max)
    StepUpPause,     // pauza 2 s po każdym kroku w górę
    StepDownMove,    // skok o 15° w dół (max -> min)
    StepDownPause,   // pauza 2 s po każdym kroku w dół
    PreSmoothPause,  // pauza 4 s przed płynnym ruchem
    SmoothUp,        // płynny powolny ruch min -> max
    EndHold,         // postój na końcu (max) przez 3 s
    SmoothDown,      // płynny powolny ruch max -> min
    Done             // koniec kalibracji (trzyma minimum)
  };

  static bool initialized = false;
  static CalibState state = CalibState::CenterHold;
  static uint32_t stateStartMs = 0;
  static uint8_t stepIdx = 0;
  static float smoothStartDeg = 0.0f;

  const float minDeg = SERVO_CENTER - MAX_SERVO_DEV; // 45.0°
  const float maxDeg = SERVO_CENTER + MAX_SERVO_DEV; // 135.0°
  const float stepDeg = 40.0f;                       // 6 etapów po 15° = 90°
  const uint8_t numSteps = 4;
  const uint32_t smoothDurationMs = 4000;             // czas płynnego przejazdu w jedną stronę (4 s)

  uint32_t now = millis();

  if (!initialized) {
    initialized = true;
    state = CalibState::CenterHold;
    stateStartMs = now;
    stepIdx = 0;
    servoCmd = SERVO_CENTER;
    setServoAngle(servoCmd);
    return;
  }

  switch (state) {
    case CalibState::CenterHold:
      servoCmd = SERVO_CENTER;
      setServoAngle(servoCmd);
      if (now - stateStartMs >= 3000) {
        stepIdx = 0;
        servoCmd = minDeg;
        setServoAngle(servoCmd);
        state = CalibState::StepUpPause;
        stateStartMs = now;
      }
      break;

    case CalibState::StepUpMove: {
      stepIdx++;
      float target = clampf(minDeg + stepIdx * stepDeg, minDeg, maxDeg);
      servoCmd = target;
      setServoAngle(servoCmd);
      state = CalibState::StepUpPause;
      stateStartMs = now;
      break;
    }

    case CalibState::StepUpPause:
      setServoAngle(servoCmd);
      if (now - stateStartMs >= 2000) {
        if (stepIdx < numSteps) {
          state = CalibState::StepUpMove;
        } else {
          stepIdx = 0;
          state = CalibState::StepDownPause;
          stateStartMs = now;
        }
      }
      break;

    case CalibState::StepDownMove: {
      stepIdx++;
      float target = clampf(maxDeg - stepIdx * stepDeg, minDeg, maxDeg);
      servoCmd = target;
      setServoAngle(servoCmd);
      state = CalibState::StepDownPause;
      stateStartMs = now;
      break;
    }

    case CalibState::StepDownPause:
      setServoAngle(servoCmd);
      if (now - stateStartMs >= 2000) {
        if (stepIdx < numSteps) {
          state = CalibState::StepDownMove;
        } else {
          state = CalibState::PreSmoothPause;
          stateStartMs = now;
        }
      }
      break;

    case CalibState::PreSmoothPause:
      setServoAngle(servoCmd);
      if (now - stateStartMs >= 4000) {
        smoothStartDeg = servoCmd;
        state = CalibState::SmoothUp;
        stateStartMs = now;
      }
      break;

    case CalibState::SmoothUp: {
      float t = clampf((float)(now - stateStartMs) / (float)smoothDurationMs, 0.0f, 1.0f);
      servoCmd = smoothStartDeg + t * (maxDeg - smoothStartDeg);
      setServoAngle(servoCmd);
      if (t >= 1.0f) {
        servoCmd = maxDeg;
        setServoAngle(servoCmd);
        state = CalibState::EndHold;
        stateStartMs = now;
      }
      break;
    }

    case CalibState::EndHold:
      servoCmd = maxDeg;
      setServoAngle(servoCmd);
      if (now - stateStartMs >= 3000) {
        smoothStartDeg = servoCmd;
        state = CalibState::SmoothDown;
        stateStartMs = now;
      }
      break;

    case CalibState::SmoothDown: {
      float t = clampf((float)(now - stateStartMs) / (float)smoothDurationMs, 0.0f, 1.0f);
      servoCmd = smoothStartDeg + t * (minDeg - smoothStartDeg);
      setServoAngle(servoCmd);
      if (t >= 1.0f) {
        servoCmd = minDeg;
        setServoAngle(servoCmd);
        state = CalibState::Done;
        stateStartMs = now;
      }
      break;
    }

    case CalibState::Done:
      servoCmd = minDeg;
      setServoAngle(servoCmd);
      break;
  }
}

// ======================= SETUP / LOOP =======================
void setup() {
  LOG_BEGIN(115200);
  bool service = (esp_reset_reason() == ESP_RST_SW) && (serviceFlag == SERVICE_MAGIC);
  serviceFlag = 0;
  if (service) runServiceMode();

  if (!telemetryBegin(odbiornikMAC)) LOGLN("ESP-NOW init failed");
  LOGF("Start. Tryb startowy: %d\n", (int)START_MODE);

  servo.attach(SERVO_PIN, 1000, 2000);
  setServoAngle(SERVO_CENTER);                   // serwo na środku do czasu uzbrojenia
  pot.begin();

  bootMs = millis();
  lastLoopMs = bootMs;
}

void loop() {
  uint32_t nowMs = millis();
  if (nowMs - lastLoopMs < LOOP_MS) return;
  lastLoopMs = nowMs;

  pot.update();
  potNormVal = pot.getNormalized();   // aktualizacja zmiennej dostępnej wszędzie
  wheelAnglePotDeg = POT_SIGN * ((potNormVal * 2) - 1) * MAX_ANGLE_MECH;
  // --- Odbiór ramek z nadajnika (jedno wywołanie na pętlę) ---
  alignas(4) uint8_t buf[248];
  uint8_t len = telemetryGetBytes(buf, sizeof(buf));
  if (len) {
    uint16_t magic = 0, N = 0;
    if (len >= 8) { memcpy(&magic, buf, 2); memcpy(&N, buf + 2, 2); }

    if (magic == TRACK_MAGIC && N >= 2 && N <= 122 && N % 2 == 0 && len == 4 + 2 * N) {
      if (!trkRunning) {                          // ramka toru
        memcpy(trk, buf + 4, 2 * N);
        trkN = N;
        uint16_t chk = 0;
        for (uint8_t i = 0; i < N; i++) chk += (uint16_t)trk[i];
        telemetrySend({ (float)N, (float)chk });  // potwierdzenie do nadajnika
      }
    } else if (len == 4 && armed) {               // pojedynczy float = komenda
      float c;
      memcpy(&c, buf, 4);
      int m = (int)lroundf(c);
      if (m == 99 && actualMode == Mode::Idle) {
        enterServiceMode();
      } else if (m == (int)Mode::Track && actualMode != Mode::Track) {
        setMode(Mode::Track);
      } else if (m == (int)Mode::Idle && actualMode != Mode::Idle) {
        setMode(Mode::Idle);
      }
    }
  }

  // --- Uzbrojenie ---
  if (!armed && (nowMs - bootMs >= ARM_DELAY_MS)) {
    armed = true;
    setMode(START_MODE);
  }

  // --- Sterowanie ---
  controlStep();


  //servoCalibrate();

  // --- Telemetria ---
  if (nowMs - lastTelemetryMs >= TELEMETRY_MS) {
    lastTelemetryMs = nowMs;
    telemetrySend({millis()/1000.0, wheelAnglePotDeg, wheelTargetDeg, servoCmd - 90, servoCmd, (int)actualMode});
#if SERIAL_OUTPUT
    LOGF("M:%d | servo:%6.1f\n", (int)actualMode, servoCmd);
#endif
  }
}