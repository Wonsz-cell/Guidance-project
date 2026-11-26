#include "TrajectoryFollowing.h"
#include <math.h>

// =====================================
// STAN WEWNĘTRZNY
// =====================================

static TrajectoryConfig cfg;
static PathType pathType = PathType::Lemniscate;

static float trajectoryT   = 0.0f;   // parametr ścieżki
static float headingOffset = 0.0f;   // obrót ścieżki względem kursu pojazdu [rad]

static const float PI_F         = 3.14159265359f;
static const float TWO_PI_F     = 6.28318530718f;
static const float DEG_TO_RAD_F = PI_F / 180.0f;
static const float RAD_TO_DEG_F = 180.0f / PI_F;

// Punkt odniesienia "czeka" na pojazd, gdy ten zostaje za nim w zakręcie:
// im większe opóźnienie kursu, tym wolniej biegnie parametr ścieżki.
// Przy opóźnieniu >= GATE_ERR_RAD referencja stoi w miejscu.
static const float GATE_ERR_RAD        = 60.0f * DEG_TO_RAD_F;
static const float GATE_MIN_CURVATURE  = 0.05f;   // [1/m] poniżej: bramkowanie wyłączone

// Lemniskata startuje w punkcie przecięcia (t = pi/2), gdzie krzywizna = 0.
static const float LEMNISCATE_T0 = PI_F / 2.0f;

// =====================================
// FUNKCJE POMOCNICZE
// =====================================

static float wrapAngle(float angle) {
    while (angle >  PI_F) angle -= TWO_PI_F;
    while (angle < -PI_F) angle += TWO_PI_F;
    return angle;
}

static float clampValue(float value, float minValue, float maxValue) {
    if (value > maxValue) return maxValue;
    if (value < minValue) return minValue;
    return value;
}

// =====================================
// LEMNISKATA - ANALITYCZNA PIERWSZA POCHODNA
//   x = a cos t / (1 + sin^2 t)
//   y = a sin t cos t / (1 + sin^2 t)
//   dx/dt = -a sin t (3 - sin^2 t) / (1 + sin^2 t)^2
//   dy/dt =  a (1 - 3 sin^2 t)     / (1 + sin^2 t)^2
// =====================================

static void lemniscateVelocity(float t, float &dx, float &dy) {
    float s  = sinf(t);
    float s2 = s * s;
    float d  = 1.0f + s2;
    float d2 = d * d;

    dx = -cfg.scale * s * (3.0f - s2) / d2;
    dy =  cfg.scale * (1.0f - 3.0f * s2) / d2;
}

// =====================================
// KURS, KRZYWIZNA I PRĘDKOŚĆ PARAMETRU
// (kurs bez obrotu headingOffset)
// =====================================

static void getPathData(float t,
                        float &heading,
                        float &curvature,
                        float &speedFactor) {

    if (pathType == PathType::Circle) {
        // x = R cos t, y = R sin t  ->  kurs = t + 90 deg, krzywizna = 1/R
        heading     = wrapAngle(t + PI_F / 2.0f);
        curvature   = 1.0f / cfg.circleRadius;
        speedFactor = cfg.circleRadius;
        return;
    }

    float dx, dy;
    lemniscateVelocity(t, dx, dy);

    // Druga pochodna: różnica centralna z POCHODNEJ ANALITYCZNEJ.
    // h = 0.01 jest bezpieczne dla float (brak dzielenia przez h^2).
    const float h = 0.01f;
    float dxp, dyp, dxm, dym;
    lemniscateVelocity(t + h, dxp, dyp);
    lemniscateVelocity(t - h, dxm, dym);

    float ddx = (dxp - dxm) / (2.0f * h);
    float ddy = (dyp - dym) / (2.0f * h);

    float v2 = dx * dx + dy * dy;
    speedFactor = sqrtf(v2);
    heading     = atan2f(dy, dx);

    float denom = v2 * speedFactor;
    curvature = (denom < 1e-6f) ? 0.0f : (dx * ddy - dy * ddx) / denom;
}

// =====================================
// INICJALIZACJA I START
// =====================================

void trajectoryFollowingInit(const TrajectoryConfig &config) {
    cfg = config;
    trajectoryFollowingStart(PathType::Lemniscate, 0.0f);
}

void trajectoryFollowingStart(PathType path, float startHeadingDeg) {
    pathType = path;
    trajectoryT = (path == PathType::Lemniscate) ? LEMNISCATE_T0 : 0.0f;

    // Obracamy ścieżkę tak, żeby kurs w punkcie startowym = kurs pojazdu.
    if ((path == PathType::Lemniscate && cfg.scale <= 0.0f) ||
        (path == PathType::Circle && cfg.circleRadius <= 0.0f)) {
        headingOffset = 0.0f;
        return;
    }
    float h, k, sf;
    getPathData(trajectoryT, h, k, sf);
    headingOffset = wrapAngle(startHeadingDeg * DEG_TO_RAD_F - h);
}

// =====================================
// GŁÓWNY REGULATOR
// =====================================

TrajectoryOutput trajectoryFollowingUpdate(
    float actualHeadingDeg,
    float actualYawRate,
    float dt) {

    TrajectoryOutput out = {};
    out.servoCommand = cfg.servoCenter;

    bool pathOk = (pathType == PathType::Lemniscate) ? (cfg.scale > 0.0f)
                                                     : (cfg.circleRadius > 0.0f);
    if (dt <= 0.0f || cfg.vehicleSpeed <= 0.0f || !pathOk) {
        return out;
    }

    // 1. Dane ścieżki w bieżącym punkcie
    float pathHeading, curvature, speedFactor;
    getPathData(trajectoryT, pathHeading, curvature, speedFactor);

    float headingRef = wrapAngle(pathHeading + headingOffset);

    // 2. Błąd kursu (zawinięty do +-pi)
    float actualHeadingRad = actualHeadingDeg * DEG_TO_RAD_F;
    float headingError = wrapAngle(headingRef - actualHeadingRad);

    // 3. Przesuwamy punkt odniesienia. Czeka na pojazd tylko wtedy, gdy ten jest
    //    ZA referencją, czyli gdy błąd kursu ma znak skrętu ścieżki (lag > 0).
    //    Gdy pojazd jest przed referencją, referencja jedzie normalnie
    //    (zwalnianie w tym przypadku zwiększałoby rozjazd).
    //    Na prostych odcinkach (krzywizna ~ 0) kierunek "za/przed" jest nieokreślony,
    //    więc bramkowanie jest tam wyłączone.
    if (speedFactor > 1e-6f) {
        float gate = 1.0f;
        if (fabsf(curvature) > GATE_MIN_CURVATURE) {
            float lag = (curvature > 0.0f) ? headingError : -headingError;
            gate = clampValue(1.0f - lag / GATE_ERR_RAD, 0.0f, 1.0f);
        }
        trajectoryT += gate * (cfg.vehicleSpeed / speedFactor) * dt;
        if (trajectoryT >= TWO_PI_F) trajectoryT -= TWO_PI_F;
    }

    // 4. Zadana prędkość kątowa: feedforward z krzywizny + korekta kursu
    float desiredYawRate = cfg.vehicleSpeed * curvature
                         + cfg.K_heading * headingError;
    float yawRateError = desiredYawRate - actualYawRate;

    // 5. Skręt: feedforward geometryczny (model rowerowy) + korekta yaw rate
    float steerFF = 0.0f;
    if (cfg.wheelbase > 0.0f) {
        float curvatureCmd = desiredYawRate / cfg.vehicleSpeed;
        steerFF = cfg.servoDegPerWheelDeg
                * atanf(cfg.wheelbase * curvatureCmd) * RAD_TO_DEG_F;
    }
    float servoCorrection = clampValue(steerFF + cfg.K_yawRate * yawRateError,
                                       -cfg.maxServoDeviation,
                                        cfg.maxServoDeviation);

    out.servoCommand     = cfg.servoCenter + cfg.steerSign * servoCorrection;
    out.headingReference = headingRef * RAD_TO_DEG_F;
    out.headingError     = headingError * RAD_TO_DEG_F;
    out.desiredYawRate   = desiredYawRate;
    out.yawRateError     = yawRateError;
    out.curvature        = curvature;
    return out;
}
