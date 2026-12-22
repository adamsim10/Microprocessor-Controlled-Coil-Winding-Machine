#pragma once
#include <Arduino.h>
#include "IStepperDriver.h"
#include "HardwareTimerPWM.h"

namespace AxisConfig {
    constexpr size_t   MAX_TRIGGERS        = 8;     ///< Pevný limit triggerů (bez dynamické alokace)
    constexpr double   MIN_SPEED_THRESHOLD = 0.001; ///< Práh pro vyhodnocení nulové rychlosti [sps]
    constexpr double   US_TO_SEC           = 1e-6;
    constexpr double   MAX_DT_SEC          = 0.1;   ///< Ochrana proti skoku při zpožděném update()
    constexpr uint32_t DEFAULT_DEBOUNCE_MS = 20;
}

/// Stavový automat osy.
enum class AxisState : uint8_t {
    IDLE,             ///< Osa stojí (nebo dobržďuje na 0)
    CONTINUOUS,       ///< Plynulá jízda zadaným směrem na cílovou rychlost
    MOVING_TO_TARGET, ///< Jízda na cílovou pozici s automatickým brzděním
    HOMING_SEARCH     ///< Hledání referenčního (home) senzoru
};

enum class TriggerType : uint8_t {
    STEP,      ///< Spuštění při překročení krokové pozice
    ITERATION  ///< Spuštění při dosažení počtu změn směru
};

enum class TriggerDir : uint8_t {
    BOTH,
    FORWARD_ONLY,
    REVERSE_ONLY
};

/// Data předávaná do uživatelských callbacků (vždy mimo ISR, bezpečné pro Logger).
struct AxisEvent {
    const char* name;
    TriggerType type;
    int64_t     steps;
    double      units;      ///< mm u LinearAxis, deg u RadialAxis, jinak kroky
    bool        forward;
    uint32_t    iteration;
};

using AxisCallback = void (*)(const AxisEvent& event);

/**
 * @brief Základní třída pro neblokující řízení osy krokového motoru.
 *
 * Řeší směr, lineární rampu zrychlení/zpomalení, pozicové triggery,
 * homing a zpracování EXTI senzoru. Fyzikální jednotky přidávají potomci.
 */
class StepperAxis {
public:
    StepperAxis(const char* name, IStepperDriver& driver, HardwareTimerPWM& pwm,
                uint32_t dir_pin, bool invert_dir = false);

    virtual void begin();
    /// Nutno volat pravidelně v loop() – aktualizuje rampu, senzory a triggery.
    virtual void update();

    // Identita a stav
    const char* getName() const;
    AxisState getState() const;
    bool isMoving() const;
    bool isHoming() const;

    // Směr a iterace (počet změn směru)
    void setDirection(bool forward);
    bool reverseDirection();
    bool isDirectionForward() const;
    uint32_t getDirectionChangeCount() const;
    void resetDirectionChangeCount();

    // Rychlost a lineární rampa (0 = okamžitá změna bez rampy)
    void setAccelerationStepsPerSec2(double accel_sps2);
    double getAccelerationStepsPerSec2() const;
    void setTargetSpeedStepsPerSec(double speed_sps);
    double getTargetSpeedStepsPerSec() const;
    double getSpeedStepsPerSec() const;

    // Neblokující pohyb
    void startContinuous(bool forward);
    void moveSteps(int64_t delta_steps);
    void moveToStep(int64_t target_step);
    void stop();

    // Homing
    virtual bool hasHomePin() const;
    virtual bool isHomeTriggered() const;
    bool startHoming(bool forward, AxisCallback on_complete = nullptr);

    // Pozice a registrace kroku z PWM přerušení
    int64_t getPositionSteps() const;
    void setPositionSteps(int64_t steps);
    void registerStep();

    // Triggery
    int addStepTrigger(int64_t target_step, AxisCallback cb, TriggerDir dir = TriggerDir::BOTH);
    int addIterationTrigger(uint32_t target_iteration, AxisCallback cb);
    bool removeTrigger(int id);
    void clearTriggers();

    // Společný EXTI senzor (koncák u LinearAxis, index otáčky u RadialAxis)
    void attachSensorSwitch(uint32_t pin, bool active_low = true, void (*isr_cb)() = nullptr,
                            uint32_t debounce_ms = AxisConfig::DEFAULT_DEBOUNCE_MS);
    void handleSensorInterrupt();
    bool isSensorTriggered() const;

protected:
    virtual double stepsToUnits(int64_t steps) const;
    virtual void onSensorInterrupt();
    virtual void processSensorFlag();
    void stopFromISR();

    struct TriggerSlot {
        bool         active      = false;
        bool         armed       = true;
        TriggerType  type        = TriggerType::STEP;
        TriggerDir   dir         = TriggerDir::BOTH;
        int64_t      target_step = 0;
        uint32_t     target_iter = 0;
        AxisCallback cb          = nullptr;
    };

    const char*       _name;
    IStepperDriver&   _driver;
    HardwareTimerPWM& _pwm;
    uint32_t          _dir_pin;
    bool              _invert_dir;
    volatile bool     _dir_forward = true;

    volatile AxisState _state             = AxisState::IDLE;
    volatile int64_t   _current_steps     = 0;
    volatile int64_t   _target_steps      = 0;
    uint32_t           _direction_changes = 0;

    double   _target_speed_sps  = 0.0;
    double   _current_speed_sps = 0.0;
    double   _accel_sps2        = 0.0;
    uint32_t _last_update_us    = 0;

    AxisCallback _homing_cb = nullptr;
    TriggerSlot  _triggers[AxisConfig::MAX_TRIGGERS];

    bool              _has_sensor        = false;
    uint32_t          _sensor_pin        = 0;
    bool              _sensor_active_low = true;
    uint32_t          _sensor_debounce_ms = AxisConfig::DEFAULT_DEBOUNCE_MS;
    volatile bool     _sensor_isr_flag   = false;
    volatile uint32_t _last_sensor_ms    = 0;

    void applySpeedMagnitude(double speed_mag);
    void updateRamp(double dt_sec, double desired_speed_mag);
    void checkTriggers(int64_t current_steps);
    void finishHoming();
};