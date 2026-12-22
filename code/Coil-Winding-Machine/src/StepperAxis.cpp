/**
 * @file StepperAxis.cpp
 * @brief Základní implementace neblokující osy krokového motoru s rampou, triggery a homingem.
 */
#include "StepperAxis.h"
#include "Logger.h"
#include <cmath>

StepperAxis::StepperAxis(const char* name, IStepperDriver& driver, HardwareTimerPWM& pwm,
                         uint32_t dir_pin, bool invert_dir)
    : _name(name != nullptr ? name : "AXIS"),
      _driver(driver),
      _pwm(pwm),
      _dir_pin(dir_pin),
      _invert_dir(invert_dir) {}

void StepperAxis::begin() {
    pinMode(_dir_pin, OUTPUT);
    setDirection(true);
    _direction_changes = 0;
    _last_update_us = micros();

    _driver.setName(_name);
    Logger::debug(_name, "Spoustim driver.begin()...");
    _driver.begin();
    Logger::debug(_name, "Spoustim pwm.begin()...");
    _pwm.begin();
}

const char* StepperAxis::getName() const { return _name; }
AxisState StepperAxis::getState() const { return _state; }
bool StepperAxis::isMoving() const { return _state != AxisState::IDLE; }
bool StepperAxis::isHoming() const { return _state == AxisState::HOMING_SEARCH; }
bool StepperAxis::isDirectionForward() const { return _dir_forward; }
uint32_t StepperAxis::getDirectionChangeCount() const { return _direction_changes; }

void StepperAxis::resetDirectionChangeCount() {
    _direction_changes = 0;
    Logger::debug(_name, "Pocitadlo iteraci (direction changes) vynulovano");
}

void StepperAxis::setDirection(bool forward) {
    if (forward != _dir_forward) {
        _direction_changes++;
    }
    _dir_forward = forward;
    bool pin_state = (forward ^ _invert_dir) ? HIGH : LOW;
    digitalWrite(_dir_pin, pin_state);
    Logger::debug(_name, "DIR pin %lu -> %s (iter=%lu)", _dir_pin, pin_state ? "HIGH" : "LOW", _direction_changes);
}

bool StepperAxis::reverseDirection() {
    setDirection(!_dir_forward);
    return _dir_forward;
}

void StepperAxis::setAccelerationStepsPerSec2(double accel_sps2) {
    _accel_sps2 = (accel_sps2 < 0.0) ? 0.0 : accel_sps2;
    Logger::debug(_name, "Akcelerace nastavena na %.2f sps^2", _accel_sps2);
}

double StepperAxis::getAccelerationStepsPerSec2() const { return _accel_sps2; }

void StepperAxis::setTargetSpeedStepsPerSec(double speed_sps) {
    _target_speed_sps = std::fabs(speed_sps);
    Logger::debug(_name, "Cilova rychlost nastavena na %.2f sps", _target_speed_sps);
}

double StepperAxis::getTargetSpeedStepsPerSec() const { return _target_speed_sps; }
double StepperAxis::getSpeedStepsPerSec() const {
    return _dir_forward ? _current_speed_sps : -_current_speed_sps;
}

void StepperAxis::startContinuous(bool forward) {
    setDirection(forward);
    _state = AxisState::CONTINUOUS;
    _last_update_us = micros();
    Logger::info(_name, "Kontinualni pohyb (%s)", forward ? "FWD" : "REV");
}

void StepperAxis::moveSteps(int64_t delta_steps) {
    if (delta_steps == 0) {
        return;
    }
    moveToStep(_current_steps + delta_steps);
}

void StepperAxis::moveToStep(int64_t target_step) {
    int64_t current = _current_steps;
    if (target_step == current) {
        stop();
        return;
    }

    _target_steps = target_step;
    setDirection(target_step > current);
    _state = AxisState::MOVING_TO_TARGET;
    _last_update_us = micros();
    Logger::info(_name, "Pohyb z %ld na %ld kroku (%s)",
                 static_cast<long>(current),
                 static_cast<long>(target_step),
                 _dir_forward ? "FWD" : "REV");
}

void StepperAxis::stop() {
    _state = AxisState::IDLE;
    _current_speed_sps = 0.0;
    _pwm.setFrequency(0.0);
    Logger::info(_name, "Osa zastavena (pozice=%ld)", static_cast<long>(_current_steps));
}

/// Okamžité zastavení bezpečné pro volání z přerušení (bez logování).
void StepperAxis::stopFromISR() {
    _pwm.setFrequency(0.0);
    _current_speed_sps = 0.0;
    _state = AxisState::IDLE;
}

bool StepperAxis::hasHomePin() const { return _has_sensor; }
bool StepperAxis::isHomeTriggered() const { return isSensorTriggered(); }

bool StepperAxis::startHoming(bool forward, AxisCallback on_complete) {
    if (!hasHomePin()) {
        Logger::error(_name, "Homing nelze spustit: neni definovan home pin!");
        return false;
    }

    _homing_cb = on_complete;

    if (isHomeTriggered()) {
        Logger::info(_name, "Homing: osa je uz na koncaku");
        finishHoming();
        return true;
    }

    setDirection(forward);
    _state = AxisState::HOMING_SEARCH;
    _last_update_us = micros();
    Logger::info(_name, "Homing spusten (%s)", forward ? "FWD" : "REV");
    return true;
}

void StepperAxis::finishHoming() {
    stop();
    _current_steps = 0;
    _target_steps = 0;
    resetDirectionChangeCount();
    Logger::info(_name, "Homing dokoncen, pozice vynulovana");

    if (_homing_cb != nullptr) {
        AxisEvent ev{
            _name,
            TriggerType::STEP,
            0,
            stepsToUnits(0),
            _dir_forward,
            _direction_changes
        };
        AxisCallback cb = _homing_cb;
        _homing_cb = nullptr;
        cb(ev);
    }
}

void StepperAxis::update() {
    uint32_t now_us = micros();
    double dt_sec = static_cast<double>(now_us - _last_update_us) * AxisConfig::US_TO_SEC;
    _last_update_us = now_us;

    if (dt_sec > AxisConfig::MAX_DT_SEC) {
        dt_sec = AxisConfig::MAX_DT_SEC;
    }

    // 1. Zpracování vlajky z externího ISR senzoru (v hlavním vlákně, bezpečné pro Logger)
    if (_sensor_isr_flag) {
        _sensor_isr_flag = false;
        processSensorFlag();
    }

    int64_t current = _current_steps;

    // 2. Stavový automat pohybu a rampy
    switch (_state) {
        case AxisState::IDLE:
            if (_current_speed_sps > AxisConfig::MIN_SPEED_THRESHOLD) {
                updateRamp(dt_sec, 0.0);
            }
            break;

        case AxisState::CONTINUOUS:
            updateRamp(dt_sec, _target_speed_sps);
            break;

        case AxisState::MOVING_TO_TARGET: {
            int64_t remaining = (_target_steps - current) * (_dir_forward ? 1 : -1);
            if (remaining <= 0) {
                stop();
            } else {
                double desired = _target_speed_sps;
                // Výpočet brzdné dráhy: v = sqrt(2 * a * s)
                if (_accel_sps2 > 0.0) {
                    double v_brake = std::sqrt(2.0 * _accel_sps2 * static_cast<double>(remaining));
                    if (v_brake < desired) {
                        desired = v_brake;
                    }
                }
                updateRamp(dt_sec, desired);
            }
            break;
        }

        case AxisState::HOMING_SEARCH:
            if (isHomeTriggered()) {
                finishHoming();
            } else {
                updateRamp(dt_sec, _target_speed_sps);
            }
            break;
    }

    // 3. Kontrola triggerů (v hlavním vlákně, mimo ISR)
    checkTriggers(current);
}

void StepperAxis::updateRamp(double dt_sec, double desired_speed_mag) {
    if (_accel_sps2 <= 0.0) {
        applySpeedMagnitude(desired_speed_mag);
        return;
    }

    double max_delta = _accel_sps2 * dt_sec;
    double diff = desired_speed_mag - _current_speed_sps;

    if (std::fabs(diff) <= max_delta) {
        applySpeedMagnitude(desired_speed_mag);
    } else {
        double next_speed = _current_speed_sps + (diff > 0.0 ? max_delta : -max_delta);
        if (next_speed < 0.0) next_speed = 0.0;
        applySpeedMagnitude(next_speed);
    }
}

void StepperAxis::applySpeedMagnitude(double speed_mag) {
    if (std::fabs(speed_mag - _current_speed_sps) < AxisConfig::MIN_SPEED_THRESHOLD) {
        return;
    }
    _current_speed_sps = speed_mag;
    _pwm.setFrequency(_current_speed_sps);
}

/// Volá se z PWM interruptu při každém vygenerovaném STEP pulzu.
void StepperAxis::registerStep() {
    _current_steps += (_dir_forward ? 1 : -1);
    if (_state == AxisState::MOVING_TO_TARGET) {
        int64_t remaining = (_target_steps - _current_steps) * (_dir_forward ? 1 : -1);
        if (remaining <= 0) {
            _pwm.setFrequency(0.0);
        }
    }
}

int64_t StepperAxis::getPositionSteps() const { return _current_steps; }
void StepperAxis::setPositionSteps(int64_t steps) { _current_steps = steps; }
double StepperAxis::stepsToUnits(int64_t steps) const { return static_cast<double>(steps); }

int StepperAxis::addStepTrigger(int64_t target_step, AxisCallback cb, TriggerDir dir) {
    if (cb == nullptr) return -1;
    for (size_t i = 0; i < AxisConfig::MAX_TRIGGERS; ++i) {
        if (!_triggers[i].active) {
            _triggers[i].active = true;
            _triggers[i].armed = true;
            _triggers[i].type = TriggerType::STEP;
            _triggers[i].dir = dir;
            _triggers[i].target_step = target_step;
            _triggers[i].cb = cb;
            Logger::debug(_name, "Pridan STEP trigger id=%u na krok %ld",
                          static_cast<unsigned>(i),
                          static_cast<long>(target_step));
            return static_cast<int>(i);
        }
    }
    Logger::warn(_name, "Nelze pridat STEP trigger: pole je plne!");
    return -1;
}

int StepperAxis::addIterationTrigger(uint32_t target_iteration, AxisCallback cb) {
    if (cb == nullptr) return -1;
    for (size_t i = 0; i < AxisConfig::MAX_TRIGGERS; ++i) {
        if (!_triggers[i].active) {
            _triggers[i].active = true;
            _triggers[i].armed = true;
            _triggers[i].type = TriggerType::ITERATION;
            _triggers[i].dir = TriggerDir::BOTH;
            _triggers[i].target_iter = target_iteration;
            _triggers[i].cb = cb;
            Logger::debug(_name, "Pridan ITER trigger id=%u na iteraci %lu",
                          static_cast<unsigned>(i), target_iteration);
            return static_cast<int>(i);
        }
    }
    Logger::warn(_name, "Nelze pridat ITER trigger: pole je plne!");
    return -1;
}

bool StepperAxis::removeTrigger(int id) {
    if (id < 0 || static_cast<size_t>(id) >= AxisConfig::MAX_TRIGGERS) {
        return false;
    }
    _triggers[id].active = false;
    _triggers[id].cb = nullptr;
    return true;
}

void StepperAxis::clearTriggers() {
    for (size_t i = 0; i < AxisConfig::MAX_TRIGGERS; ++i) {
        _triggers[i].active = false;
        _triggers[i].cb = nullptr;
    }
}

void StepperAxis::checkTriggers(int64_t current_steps) {
    for (size_t i = 0; i < AxisConfig::MAX_TRIGGERS; ++i) {
        TriggerSlot& t = _triggers[i];
        if (!t.active || t.cb == nullptr) {
            continue;
        }

        if (t.type == TriggerType::STEP) {
            bool dir_ok = (t.dir == TriggerDir::BOTH) ||
                          (t.dir == TriggerDir::FORWARD_ONLY && _dir_forward) ||
                          (t.dir == TriggerDir::REVERSE_ONLY && !_dir_forward);

            bool crossed = _dir_forward ? (current_steps >= t.target_step) : (current_steps <= t.target_step);

            if (crossed && dir_ok && t.armed) {
                t.armed = false;
                AxisEvent ev{
                    _name,
                    TriggerType::STEP,
                    current_steps,
                    stepsToUnits(current_steps),
                    _dir_forward,
                    _direction_changes
                };
                t.cb(ev);
            } else if (!crossed && !t.armed) {
                // Znovu vyzbrojí trigger po návratu osy za prahovou hodnotu
                t.armed = true;
            }
        } else if (t.type == TriggerType::ITERATION) {
            if (_direction_changes >= t.target_iter && t.armed) {
                t.armed = false;
                AxisEvent ev{
                    _name,
                    TriggerType::ITERATION,
                    current_steps,
                    stepsToUnits(current_steps),
                    _dir_forward,
                    _direction_changes
                };
                t.cb(ev);
            } else if (_direction_changes < t.target_iter && !t.armed) {
                t.armed = true;
            }
        }
    }
}

void StepperAxis::attachSensorSwitch(uint32_t pin, bool active_low, void (*isr_cb)(), uint32_t debounce_ms) {
    _sensor_pin = pin;
    _sensor_active_low = active_low;
    _sensor_debounce_ms = debounce_ms;
    _has_sensor = true;
    pinMode(_sensor_pin, INPUT_PULLUP);

    if (isr_cb != nullptr) {
        attachInterrupt(digitalPinToInterrupt(_sensor_pin),
                        isr_cb,
                        active_low ? FALLING : RISING);
    }
    Logger::debug(_name, "Sensor pin %lu pripojen (%s, debounce=%lu ms)",
                  _sensor_pin, active_low ? "FALLING" : "RISING", _sensor_debounce_ms);
}

bool StepperAxis::isSensorTriggered() const {
    if (!_has_sensor) return false;
    bool state = (digitalRead(_sensor_pin) == HIGH);
    return _sensor_active_low ? !state : state;
}

/// Vstupní bod EXTI přerušení se softwarovým ošetřením zákmitů (debounce).
void StepperAxis::handleSensorInterrupt() {
    uint32_t now = millis();
    if ((now - _last_sensor_ms) < _sensor_debounce_ms) {
        return;
    }
    _last_sensor_ms = now;
    onSensorInterrupt();
}

void StepperAxis::onSensorInterrupt() {
    _sensor_isr_flag = true;
}

void StepperAxis::processSensorFlag() {
    // Výchozí chování prázdné – potomek si přepíše podle potřeby
}