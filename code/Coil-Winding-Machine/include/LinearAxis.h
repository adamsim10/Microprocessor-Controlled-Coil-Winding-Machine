#pragma once
#include <Arduino.h>
#include "StepperAxis.h"

/**
 * @brief Lineární osa s převodem kroků na milimetry (např. posuv vodiče / traverse).
 *
 * Při najetí na koncák v režimu HOMING_SEARCH nebo směrem REV okamžitě zastaví motor z ISR.
 */
class LinearAxis : public StepperAxis {
public:
    static constexpr uint32_t NO_HOME_PIN = 0xFFFFFFFFUL;

    /**
     * @param full_steps_per_rev Počet celých kroků motoru na otáčku (obvykle 200).
     * @param lead_mm_per_rev Stoupání šroubu / posuv na 1 otáčku v mm.
     * @param home_pin Volitelný pin koncového spínače (NO_HOME_PIN = vypnuto).
     */
    LinearAxis(const char* name, IStepperDriver& driver, HardwareTimerPWM& pwm, uint32_t dir_pin,
               uint16_t full_steps_per_rev, double lead_mm_per_rev,
               uint32_t home_pin = NO_HOME_PIN, bool invert_dir = false);

    void begin() override;
    bool hasHomePin() const override;
    bool isHomeTriggered() const override;

    /// Vrátí aktuální počet mikrokroků na 1 mm posuvu.
    double getStepsPerMm() const;

    void setAccelerationMMs2(double accel_mms2);
    void setTargetSpeedMMs(double mm_per_sec);
    double getPositionMM() const;

    /// Relativní posuv v mm (započítává zlomkové kroky pro prevenci kumulace chyby).
    void moveMM(double delta_mm);
    /// Absolutní posuv na cílovou pozici v mm.
    void moveToMM(double target_mm);

    int addPositionTriggerMM(double pos_mm, AxisCallback cb, TriggerDir dir = TriggerDir::BOTH);

protected:
    double stepsToUnits(int64_t steps) const override;
    void onSensorInterrupt() override;
    void processSensorFlag() override;

private:
    uint16_t      _full_steps_per_rev;
    double        _lead_mm_per_rev;
    uint32_t      _home_pin;
    double        _fractional_steps = 0.0;
    volatile bool _was_homing_isr   = false;
};