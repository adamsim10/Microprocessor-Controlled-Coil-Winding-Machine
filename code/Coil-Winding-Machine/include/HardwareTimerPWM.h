#pragma once
#include <Arduino.h>

/**
 * @brief Generátor STEP pulzů pomocí hardwarového timeru STM32.
 *
 * Pracuje v režimu PWM1 s 50% střídou a frekvencí v jednotkách Hz (kroků/s).
 * Na každý vygenerovaný krok umí vyvolat zaregistrovaný interrupt callback.
 */
class HardwareTimerPWM {
public:
    /**
     * @param tim_instance Ukazatel na HW timer (např. TIM2, TIM4).
     * @param step_pin Výstupní pin pro signál STEP.
     * @param channel Kanál timeru (0 = automatická detekce z PinMap_PWM).
     * @param af Alternate function z datasheetu (volitelné).
     */
    HardwareTimerPWM(TIM_TypeDef* tim_instance, uint32_t step_pin,
                     uint32_t channel = 0, uint32_t af = 0);
    ~HardwareTimerPWM();

    /// Nakonfiguruje timer, pin a spustí čítač s nulovou frekvencí.
    void begin();

    /// Nastaví výstupní frekvenci v Hz (hodnoty <= 0.1 Hz zastaví výstup).
    void setFrequency(double freq_hz);

    /// Vrátí aktuálně nastavenou frekvenci v Hz.
    double getFrequency() const;

    /// Připojí ISR callback volaný při každém pulzu (typicky axis.registerStep()).
    void attachStepCallback(callback_function_t callback);

private:
    TIM_TypeDef*   _tim = nullptr;
    HardwareTimer* _htim = nullptr;
    uint32_t       _pin = 0;
    uint32_t       _channel = 0;
    uint32_t       _af = 0;
    double         _current_freq = 0.0;
};