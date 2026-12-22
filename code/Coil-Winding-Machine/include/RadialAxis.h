#pragma once
#include <Arduino.h>
#include "StepperAxis.h"

/**
 * @brief Rotační osa s převodem kroků na stupně, radiány, RPM a obvodovou rychlost.
 *
 * Připojený EXTI senzor slouží jako index senzor – nezastavuje pohyb, ale počítá otáčky.
 */
class RadialAxis : public StepperAxis {
public:
    static constexpr double DEG_PER_REV = 360.0;
    static constexpr double SEC_PER_MIN = 60.0;

    /**
     * @param full_steps_per_rev Počet celých kroků motoru na otáčku (obvykle 200).
     * @param radius_mm Poloměr cívky v mm (pro výpočet obvodové rychlosti drátu).
     */
    RadialAxis(const char* name, IStepperDriver& driver, HardwareTimerPWM& pwm, uint32_t dir_pin,
               uint16_t full_steps_per_rev, double radius_mm = 0.0, bool invert_dir = false);

    double getStepsPerRev() const;

    void setTargetSpeedRPM(double rpm);
    void setTargetSpeedDegS(double deg_per_sec);
    void setTargetSpeedRadS(double rad_per_sec);
    void setTargetWireSpeedMMs(double mm_per_sec);

    void moveDeg(double delta_deg);
    void moveToDeg(double target_deg);
    void moveRevolutions(double revs);

    double getPositionDeg() const;
    double getPositionRad() const;

    /// Vrátí počet otáček napočítaných z index senzoru.
    uint32_t getRevCount() const { return _rev_count; }
    /// Vynuluje počítadlo otáček z index senzoru.
    void resetRevCount() { _rev_count = 0; }

    int addPositionTriggerDeg(double pos_deg, AxisCallback cb, TriggerDir dir = TriggerDir::BOTH);

protected:
    double stepsToUnits(int64_t steps) const override;
    void onSensorInterrupt() override;
    void processSensorFlag() override;

private:
    uint16_t          _full_steps_per_rev;
    double            _radius_mm;
    volatile uint32_t _rev_count = 0;
};