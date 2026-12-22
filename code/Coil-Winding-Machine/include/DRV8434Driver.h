#pragma once
#include <Arduino.h>
#include <SPI.h>
#include "IStepperDriver.h"

/**
 * @brief Režimy rozpadu proudu (decay mode) pro DRV8434S (registr CTRL2).
 */
enum class DRV8434DecayMode : uint8_t {
    SLOW_INCREASING_SLOW_DECREASING = 0x00,
    SLOW_INCREASING_MIXED30         = 0x01,
    SLOW_INCREASING_MIXED60         = 0x02,
    MIXED30_MIXED30                 = 0x03,
    MIXED60_MIXED60                 = 0x04,
    SMART_TUNE_DYNAMIC_DECAY        = 0x05,
    SMART_TUNE_RIPPLE_CONTROL       = 0x06,
    SMART_TUNE_DYNAMIC_DECAY_ALT    = 0x07
};

/**
 * @brief Doba vypnutí PWM (TOFF) pro regulaci proudu DRV8434S.
 */
enum class DRV8434Toff : uint8_t {
    US_7  = 0x00,
    US_16 = 0x01,
    US_24 = 0x02,
    US_32 = 0x03
};

/**
 * @brief Struktura s dekódovanými příznaky chyb DRV8434S (registry FAULT, DIAG1, DIAG2).
 */
struct DRV8434Faults {
    uint8_t raw_fault = 0;
    uint8_t raw_diag1 = 0;
    uint8_t raw_diag2 = 0;

    bool fault_active = false; ///< Obecný příznak aktivní chyby (nFAULT)
    bool spi_error    = false; ///< Chyba SPI komunikace
    bool uvlo         = false; ///< Podpětí napájení VM
    bool cpuv         = false; ///< Podpětí nábojové pumpy (charge pump)
    bool ocp          = false; ///< Nadproud / zkrat
    bool stl          = false; ///< Detekce ztráty kroku / zablokování (stall)
    bool tf           = false; ///< Přehřátí čipu (thermal fault)
    bool old          = false; ///< Rozpojená cívka (open load)

    /// Vrací true, pokud je aktivní libovolný chybový příznak.
    bool hasAnyFault() const {
        return fault_active || spi_error || uvlo || cpuv || ocp || stl || tf || old;
    }
};

/**
 * @brief Vysokoúrovňová konfigurace registrů CTRL1–CTRL3 driveru DRV8434S.
 */
struct DRV8434Config {
    bool             en_out              = true;
    DRV8434Toff      toff                = DRV8434Toff::US_7;
    DRV8434DecayMode decay_mode          = DRV8434DecayMode::SMART_TUNE_RIPPLE_CONTROL;
    uint16_t         microsteps          = 16;
    uint8_t          trq_dac_raw         = 0;     ///< 0..15 (0 = 100 % proudu, 15 = 6.25 %)
    bool             enable_spi_step_dir = false; ///< false = externí piny STEP/DIR
};

/**
 * @brief Driver krokového motoru Texas Instruments DRV8434S ovládaný přes SPI (MODE1).
 */
class DRV8434Driver : public IStepperDriver {
public:
    /**
     * @param cs_pin Pin Chip Select (nSCS).
     * @param spi Reference na SPI sběrnici.
     * @param max_ifs_ma Maximální proud full-scale daný HW odporem VREF/RREF v mA.
     * @param spi_freq_hz Frekvence SPI komunikace (výchozí 1 MHz).
     */
    DRV8434Driver(uint32_t cs_pin, SPIClass& spi, float max_ifs_ma, uint32_t spi_freq_hz = 1000000UL);

    bool begin() override;
    bool setMicrostepping(uint16_t microsteps) override;
    uint16_t getMicrostepping() const override { return _microsteps; }
    bool setCurrent(uint16_t current_mA) override;
    void setName(const char* name) override;

    uint8_t readRegister(uint8_t reg_addr);
    void writeRegister(uint8_t reg_addr, uint8_t value);
    void clearFaults();

    DRV8434Faults getFaults();
    void logFaults(const char* tag = nullptr);
    DRV8434Config getConfig();
    bool applyConfig(const DRV8434Config& cfg);

private:
    uint32_t _cs;
    SPIClass& _spi;
    float _max_ifs_ma;
    SPISettings _spi_settings;
    uint16_t _microsteps = 16;
    const char* _name = "DRV8434";

    static uint8_t microstepsToCode(uint16_t microsteps, bool& valid);
    static uint16_t codeToMicrosteps(uint8_t code);
};