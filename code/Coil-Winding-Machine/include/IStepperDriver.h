#pragma once
#include <Arduino.h>

/**
 * @brief Společné rozhraní (abstrakce) pro drivery krokových motorů.
 *
 * Umožňuje třídám StepperAxis, LinearAxis a RadialAxis pracovat nezávisle
 * na konkrétním čipu driveru (DRV8434S, MP6602 apod.).
 */
class IStepperDriver {
public:
    virtual ~IStepperDriver() = default;

    /// Inicializuje komunikaci a výchozí stav driveru.
    virtual bool begin() = 0;

    /// Nastaví dělení kroků (např. 1, 2, 4, 8, 16, 32...).
    virtual bool setMicrostepping(uint16_t microsteps) = 0;

    /// Nastaví pracovní proud motoru v miliampérech (mA).
    virtual bool setCurrent(uint16_t current_mA) = 0;

    /// Nastaví pojmenování pro přehlednější logování (např. "WINDER", "TRAVERSE").
    virtual void setName(const char* name) { (void)name; }

    /// Vrátí aktuálně nastavené mikrokrokování.
    virtual uint16_t getMicrostepping() const { return 1; }
};