#ifndef TRAJECTORY_FOLLOWING_H
#define TRAJECTORY_FOLLOWING_H

// Rodzaj ścieżki. Obie są jeżdżone w kierunku przeciwnym do ruchu wskazówek
// zegara (dodatnia krzywizna = skręt w lewo = dodatni yaw rate).
enum class PathType {
    Lemniscate,   // ósemka (lemniskata Bernoulliego)
    Circle        // okrąg
};

struct TrajectoryConfig {

    float scale;                // Lemniscate: parametr a [m] (ósemka ma szerokość 2a)
    float circleRadius;         // Circle: promień [m]
    float vehicleSpeed;         // Zakładana prędkość pojazdu [m/s]

    float K_heading;            // Wzmocnienie błędu kursu [1/s]
    float K_yawRate;            // Wzmocnienie błędu prędkości kątowej [deg serwa / (rad/s)]

    float wheelbase;            // Rozstaw osi [m] (0 = wyłącza feedforward skrętu)
    float servoDegPerWheelDeg;  // Stopnie serwa na stopień skrętu kół (przełożenie)
    float steerSign;            // +1 / -1: znak skrętu (zależy od montażu serwa)

    float servoCenter;          // Neutralne położenie serwa [deg]
    float maxServoDeviation;    // Maksymalne wychylenie serwa od środka [deg]
};

struct TrajectoryOutput {

    float servoCommand;      // Pozycja serwa [deg]

    float headingReference;  // Zadany kurs [deg]
    float curvature;         // Krzywizna ścieżki [1/m]

    float desiredYawRate;    // Zadana prędkość kątowa [rad/s]

    float headingError;      // Błąd kursu [deg]
    float yawRateError;      // Błąd prędkości kątowej [rad/s]

};

// Zapamiętuje konfigurację (wywołaj raz w setup()).
void trajectoryFollowingInit(const TrajectoryConfig &config);

// Startuje ścieżkę od bieżącego miejsca: ścieżka jest obrócona tak, żeby jej
// kurs w punkcie startowym równał się aktualnemu kursowi pojazdu.
// Lemniskata startuje w punkcie przecięcia (krzywizna = 0).
void trajectoryFollowingStart(PathType path, float startHeadingDeg);

// Jeden krok regulatora. actualHeadingDeg [deg], actualYawRate [rad/s], dt [s].
TrajectoryOutput trajectoryFollowingUpdate(
    float actualHeadingDeg,
    float actualYawRate,
    float dt
);

#endif
