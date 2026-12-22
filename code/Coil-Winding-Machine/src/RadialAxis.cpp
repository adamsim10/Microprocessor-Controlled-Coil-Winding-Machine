/**
 * @file RadialAxis.cpp
 * @brief Implementace rotační osy (převod na stupně, radiány, RPM, obvodovou rychlost a index otáček).
 */
#include "RadialAxis.h"
#include "Logger.h"

RadialAxis::RadialAxis(const char* name, IStepperDriver& driver, HardwareTimerPWM& pwm, uint32_t dir_pin,
                       uint16_t full_steps_per_rev, double radius_mm, bool invert_dir)
    : StepperAxis(name, driver, pwm, dir_pin, invert_dir),
      _full_steps_per_rev(full_steps_per_rev), _radius_mm(radius_mm) {}

void RadialAxis::onSensorInterrupt() {
    // Na radiální ose nezastavujeme – pouze počítáme otáčky z index senzoru
    if (_dir_forward) {
        _rev_count++;
    } else if (_rev_count > 0) {
        _rev_count--;
    }
    _sensor_isr_flag = true;
}

void RadialAxis::processSensorFlag() {
    Logger::debug(_name, "Dokoncena otacka #%lu", _rev_count);
}

double RadialAxis::getStepsPerRev() const {
    return static_cast<double>(_full_steps_per_rev) * static_cast<double>(_driver.getMicrostepping());
}

void RadialAxis::setTargetSpeedRPM(double rpm) {
    setTargetSpeedStepsPerSec((rpm / SEC_PER_MIN) * getStepsPerRev());
}

void RadialAxis::setTargetSpeedDegS(double deg_per_sec) {
    setTargetSpeedStepsPerSec((deg_per_sec / DEG_PER_REV) * getStepsPerRev());
}

void RadialAxis::setTargetSpeedRadS(double rad_per_sec) {
    setTargetSpeedStepsPerSec((rad_per_sec / (2.0 * PI)) * getStepsPerRev());
}

void RadialAxis::setTargetWireSpeedMMs(double mm_per_sec) {
    if (_radius_mm <= 0.0) {
        Logger::warn(_name, "Polomer je 0, nelze nastavit obvodovou rychlost!");
        return;
    }
    double circumference = 2.0 * PI * _radius_mm;
    setTargetSpeedStepsPerSec((mm_per_sec / circumference) * getStepsPerRev());
}

void RadialAxis::moveDeg(double delta_deg) {
    int64_t delta_steps = static_cast<int64_t>((delta_deg / DEG_PER_REV) * getStepsPerRev());
    moveSteps(delta_steps);
}

void RadialAxis::moveToDeg(double target_deg) {
    int64_t target_step = static_cast<int64_t>((target_deg / DEG_PER_REV) * getStepsPerRev());
    moveToStep(target_step);
}

void RadialAxis::moveRevolutions(double revs) {
    int64_t delta_steps = static_cast<int64_t>(revs * getStepsPerRev());
    moveSteps(delta_steps);
}

double RadialAxis::getPositionDeg() const {
    return (static_cast<double>(_current_steps) / getStepsPerRev()) * DEG_PER_REV;
}

double RadialAxis::getPositionRad() const {
    return (static_cast<double>(_current_steps) / getStepsPerRev()) * (2.0 * PI);
}

double RadialAxis::stepsToUnits(int64_t steps) const {
    return (static_cast<double>(steps) / getStepsPerRev()) * DEG_PER_REV;
}

int RadialAxis::addPositionTriggerDeg(double pos_deg, AxisCallback cb, TriggerDir dir) {
    int64_t target_step = static_cast<int64_t>((pos_deg / DEG_PER_REV) * getStepsPerRev());
    return addStepTrigger(target_step, cb, dir);
}