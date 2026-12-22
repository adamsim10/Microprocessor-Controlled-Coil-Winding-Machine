/**
 * @file LinearAxis.cpp
 * @brief Implementace lineární osy (převod kroků na mm, koncový spínač a homing).
 */
#include "LinearAxis.h"
#include "Logger.h"

LinearAxis::LinearAxis(const char* name, IStepperDriver& driver, HardwareTimerPWM& pwm, uint32_t dir_pin,
                       uint16_t full_steps_per_rev, double lead_mm_per_rev,
                       uint32_t home_pin, bool invert_dir)
    : StepperAxis(name, driver, pwm, dir_pin, invert_dir),
      _full_steps_per_rev(full_steps_per_rev),
      _lead_mm_per_rev(lead_mm_per_rev),
      _home_pin(home_pin) {}

void LinearAxis::begin() {
    StepperAxis::begin();
    if (_home_pin != NO_HOME_PIN) {
        pinMode(_home_pin, INPUT_PULLUP);
        Logger::debug(_name, "Home pin %lu nastaven jako INPUT_PULLUP", _home_pin);
    } else if (!_has_sensor) {
        Logger::info(_name, "Home pin nenastaven (homing zakazan)");
    }
}

bool LinearAxis::hasHomePin() const {
    return (_home_pin != NO_HOME_PIN) || _has_sensor;
}

bool LinearAxis::isHomeTriggered() const {
    if (_has_sensor) {
        return isSensorTriggered();
    }
    return (_home_pin != NO_HOME_PIN) && (digitalRead(_home_pin) == LOW);
}

void LinearAxis::onSensorInterrupt() {
    // Koncák na lineární ose: okamžité zastavení při homingu nebo jízdě ke koncáku (REV)
    if (_state == AxisState::HOMING_SEARCH || !_dir_forward) {
        _was_homing_isr = (_state == AxisState::HOMING_SEARCH);
        stopFromISR();
        _sensor_isr_flag = true;
    }
}

void LinearAxis::processSensorFlag() {
    if (_was_homing_isr) {
        _was_homing_isr = false;
        finishHoming();
    } else {
        Logger::warn(_name, "Naraz na koncak (ISR)! Osa zastavena.");
    }
}

double LinearAxis::getStepsPerMm() const {
    double steps_per_rev = static_cast<double>(_full_steps_per_rev) * static_cast<double>(_driver.getMicrostepping());
    return steps_per_rev / _lead_mm_per_rev;
}

void LinearAxis::setAccelerationMMs2(double accel_mms2) {
    setAccelerationStepsPerSec2(accel_mms2 * getStepsPerMm());
}

void LinearAxis::setTargetSpeedMMs(double mm_per_sec) {
    setTargetSpeedStepsPerSec(mm_per_sec * getStepsPerMm());
}

double LinearAxis::getPositionMM() const {
    return static_cast<double>(_current_steps) / getStepsPerMm();
}

double LinearAxis::stepsToUnits(int64_t steps) const {
    return static_cast<double>(steps) / getStepsPerMm();
}

void LinearAxis::moveMM(double delta_mm) {
    // Akumulace zlomkových kroků zabraňuje dlouhodobé chybě při mnoha malých posuvech
    _fractional_steps += delta_mm * getStepsPerMm();
    int64_t whole_steps = static_cast<int64_t>(_fractional_steps);
    _fractional_steps -= static_cast<double>(whole_steps);
    moveSteps(whole_steps);
}

void LinearAxis::moveToMM(double target_mm) {
    int64_t target_step = static_cast<int64_t>(target_mm * getStepsPerMm());
    moveToStep(target_step);
}

int LinearAxis::addPositionTriggerMM(double pos_mm, AxisCallback cb, TriggerDir dir) {
    int64_t target_step = static_cast<int64_t>(pos_mm * getStepsPerMm());
    return addStepTrigger(target_step, cb, dir);
}