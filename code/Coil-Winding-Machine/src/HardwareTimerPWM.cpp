/**
 * @file HardwareTimerPWM.cpp
 * @brief Generování přesných STEP pulzů pomocí hardwarového timeru STM32.
 */
#include "HardwareTimerPWM.h"
#include "Logger.h"

namespace PWMConfig {
    constexpr uint32_t TIMER_TICK_HZ = 1000000UL; ///< Rozlišení časovače: 1 MHz (1 us na tick)
    constexpr double   MIN_FREQ_HZ   = 0.1;       ///< Frekvence pod touto hodnotou zastaví výstup
    constexpr uint32_t MIN_ARR_VALUE = 2;         ///< Minimální hodnota ARR pro validní PWM
}

namespace {
    /// Pomocný převod ukazatele na instanci timeru na textový název pro logování.
    const char* timToName(TIM_TypeDef* tim) {
        if (tim == nullptr) return "NULL";
#ifdef TIM1
        if (tim == TIM1)  return "TIM1";
#endif
#ifdef TIM2
        if (tim == TIM2)  return "TIM2";
#endif
#ifdef TIM3
        if (tim == TIM3)  return "TIM3";
#endif
#ifdef TIM4
        if (tim == TIM4)  return "TIM4";
#endif
#ifdef TIM6
        if (tim == TIM6)  return "TIM6";
#endif
#ifdef TIM7
        if (tim == TIM7)  return "TIM7";
#endif
#ifdef TIM8
        if (tim == TIM8)  return "TIM8";
#endif
#ifdef TIM15
        if (tim == TIM15) return "TIM15";
#endif
#ifdef TIM16
        if (tim == TIM16) return "TIM16";
#endif
#ifdef TIM17
        if (tim == TIM17) return "TIM17";
#endif
#ifdef TIM20
        if (tim == TIM20) return "TIM20";
#endif
        return "UNKNOWN";
    }
}

HardwareTimerPWM::HardwareTimerPWM(TIM_TypeDef* tim_instance, uint32_t step_pin,
                                   uint32_t channel, uint32_t af)
    : _tim(tim_instance), _pin(step_pin), _channel(channel), _af(af) {
}

HardwareTimerPWM::~HardwareTimerPWM() {
    if (_htim != nullptr) {
        delete _htim;
        _htim = nullptr;
    }
}

void HardwareTimerPWM::begin() {
    Logger::debug("PWM", "Inicializuji pin %lu (%s)", _pin, timToName(_tim));

    PinName target_pn = digitalPinToPinName(_pin);
    // Speciální mapování pro STM32G4: PA12 na TIM4 vyžaduje alternativní PinName
    if (target_pn == PA_12 && _tim == TIM4) {
        target_pn = PA_12_ALT1;
    }

    // Pokud nebyl kanál předán ručně v konstruktoru, vezmeme ho z PinMap_PWM
    if (_channel == 0) {
        uint32_t func = pinmap_function(target_pn, PinMap_PWM);
        _channel = STM_PIN_CHANNEL(func);
    }

    Logger::debug("PWM", "Detekovan kanal: %lu", _channel);

    if (_channel == 0) {
        Logger::error("PWM", "Chyba: Pin %lu nema PWM kanal na %s!", _pin, timToName(_tim));
        return;
    }

    _htim = new HardwareTimer(_tim);
    _htim->setPrescaleFactor(_htim->getTimerClkFreq() / PWMConfig::TIMER_TICK_HZ);
    _htim->setMode(_channel, TIMER_OUTPUT_COMPARE_PWM1, target_pn);
    // Povolení preload registru ARR (TIM_CR1_ARPE) pro hladkou změnu frekvence bez glitchů
    _htim->getHandle()->Instance->CR1 |= TIM_CR1_ARPE;

    setFrequency(0.0);
    _htim->resume();
    Logger::info("PWM", "Timer na pinu %lu spusten (%s, ch=%lu)",
                 _pin, timToName(_tim), _channel);
}

void HardwareTimerPWM::setFrequency(double freq_hz) {
    if (_htim == nullptr) {
        Logger::error("PWM", "setFrequency volano pred begin()!");
        return;
    }

    // Nulová nebo příliš nízká frekvence: nastavení CCR = 0 zastaví generování pulzů
    if (freq_hz <= PWMConfig::MIN_FREQ_HZ) {
        _htim->setCaptureCompare(_channel, 0, TICK_COMPARE_FORMAT);
        _current_freq = 0.0;
        Logger::trace("PWM", "Pin %lu zastaven (freq <= %.1f Hz)", _pin, PWMConfig::MIN_FREQ_HZ);
        return;
    }

    // Výpočet periody (ARR) a 50% střídy (CCR = arr / 2)
    uint32_t arr = static_cast<uint32_t>(static_cast<double>(PWMConfig::TIMER_TICK_HZ) / freq_hz);
    if (arr < PWMConfig::MIN_ARR_VALUE) {
        arr = PWMConfig::MIN_ARR_VALUE;
    }

    _htim->setOverflow(arr, TICK_FORMAT);
    _htim->setCaptureCompare(_channel, arr / 2, TICK_COMPARE_FORMAT);

    // Pokud byl timer zastavený, vynutí okamžité načtení ARR a CCR
    if (_current_freq <= PWMConfig::MIN_FREQ_HZ) {
        _htim->refresh();
    }

    _current_freq = freq_hz;
    Logger::trace("PWM", "Pin %lu freq=%.2f Hz (ARR=%lu, CCR=%lu)", _pin, freq_hz, arr - 1, arr / 2);
}

double HardwareTimerPWM::getFrequency() const {
    return _current_freq;
}

void HardwareTimerPWM::attachStepCallback(callback_function_t callback) {
    if (_htim != nullptr) {
        _htim->attachInterrupt(callback);
        Logger::debug("PWM", "Step callback pripojen na pin %lu", _pin);
    }
}