#include "PotentiometerReader.h"
#include <algorithm>
#include <cmath>

PotentiometerReader::PotentiometerReader(uint8_t pin,
                                       uint16_t rawMin,
                                       uint16_t rawMax,
                                       uint8_t samples,
                                       float emaAlpha,
                                       uint32_t sampleIntervalMs)
    : _pin(pin),
      _rawMin(rawMin),
      _rawMax(rawMax),
      _samples(samples == 0 ? 1 : samples),
      _emaAlpha(emaAlpha),
      _sampleIntervalMs(sampleIntervalMs) {}

void PotentiometerReader::begin() {
    pinMode(_pin, INPUT);
    analogReadResolution(12); // 0..4095
    analogSetPinAttenuation(_pin, ADC_11db); // pełny zakres ~0..3.3V

    _raw = readAveragedRaw();
    _filteredRaw = static_cast<float>(_raw);
    _initialized = true;
    _lastSampleMs = millis();
}

uint16_t PotentiometerReader::readAveragedRaw() const {
    uint32_t sum = 0;
    for (uint8_t i = 0; i < _samples; ++i) {
        sum += analogRead(_pin);
    }
    return static_cast<uint16_t>(sum / _samples);
}

void PotentiometerReader::update() {
    const uint32_t now = millis();
    if (now - _lastSampleMs < _sampleIntervalMs) {
        return;
    }
    _lastSampleMs = now;

    _raw = readAveragedRaw();
    const float sampleF = static_cast<float>(_raw);

    if (!_initialized) {
        _filteredRaw = sampleF;
        _initialized = true;
    } else {
        _filteredRaw = _emaAlpha * sampleF + (1.0f - _emaAlpha) * _filteredRaw;
    }
}

void PotentiometerReader::setRawRange(uint16_t rawMin, uint16_t rawMax) {
    _rawMin = rawMin;
    _rawMax = rawMax;
}

void PotentiometerReader::calibrateMin() {
    _rawMin = readAveragedRaw();
    _filteredRaw = static_cast<float>(_rawMin);
}

void PotentiometerReader::calibrateMax() {
    _rawMax = readAveragedRaw();
    _filteredRaw = static_cast<float>(_rawMax);
}

float PotentiometerReader::getNormalized() const {
    if (_rawMax == _rawMin) {
        return 0.0f;
    }

    // Obsługuje zarówno przypadek rawMax > rawMin, jak i odwrócony rawMax < rawMin
    const float span = static_cast<float>(_rawMax) - static_cast<float>(_rawMin);
    const float norm = (static_cast<float>(_filteredRaw) - static_cast<float>(_rawMin)) / span;

    return std::clamp(norm, 0.0f, 1.0f);
}

float PotentiometerReader::getPercent() const {
    return getNormalized() * 100.0f;
}

float PotentiometerReader::getMapped(float outMin, float outMax) const {
    return outMin + getNormalized() * (outMax - outMin);
}

float PotentiometerReader::getVoltage(float vRef) const {
    return (static_cast<float>(_filteredRaw) / 4095.0f) * vRef;
}