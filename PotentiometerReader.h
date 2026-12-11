#pragma once

#include <Arduino.h>

class PotentiometerReader {
public:
    PotentiometerReader(uint8_t pin,
                        uint16_t rawMin = 0,
                        uint16_t rawMax = 4095,
                        uint8_t samples = 16,
                        float emaAlpha = 0.25f,
                        uint32_t sampleIntervalMs = 20);

    void begin();
    void update();

    // Ustawienie lub kalibracja faktycznego zakresu (np. po ograniczeniu skoku)
    void setRawRange(uint16_t rawMin, uint16_t rawMax);
    void calibrateMin();
    void calibrateMax();

    // Odczyty
    uint16_t getRaw() const { return _raw; }
    float getFilteredRaw() const { return _filteredRaw; }
    float getNormalized() const; // [0.0f .. 1.0f] w ramach [rawMin, rawMax]
    float getPercent() const;    // [0.0f .. 100.0f]
    float getMapped(float outMin, float outMax) const;
    float getVoltage(float vRef = 3.3f) const;

    uint16_t getRawMin() const { return _rawMin; }
    uint16_t getRawMax() const { return _rawMax; }

private:
    uint16_t readAveragedRaw() const;

    uint8_t _pin;
    uint16_t _rawMin;
    uint16_t _rawMax;
    uint8_t _samples;
    float _emaAlpha;
    uint32_t _sampleIntervalMs;

    uint16_t _raw = 0;
    float _filteredRaw = 0.0f;
    bool _initialized = false;
    uint32_t _lastSampleMs = 0;
};