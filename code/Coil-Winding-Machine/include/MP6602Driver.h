#pragma once
#include <Arduino.h>
#include <SPI.h>
#include "IStepperDriver.h"

/// Čas do přechodu na přídržný proud (Auto-Hold).
enum class MP6602AutoHoldTime : uint8_t {
    DISABLED = 0x00,
    MS_15_6  = 0x01,
    MS_31_3  = 0x02,
    MS_62_5  = 0x03,
    MS_125   = 0x04,
    MS_250   = 0x05,
    MS_500   = 0x06,
    MS_1000  = 0x07
};

/// Doba vypnutí PWM (Off-time) v mikrosekundách.
enum class MP6602Toff : uint8_t {
    US_20 = 0x00,
    US_25 = 0x01,
    US_30 = 0x02,
    US_35 = 0x03,
    US_40 = 0x04,
    US_45 = 0x05,
    US_50 = 0x06,
    US_55 = 0x07
};

/// Doba maskování proudového komparátoru (Blanking time).
enum class MP6602BlankingTime : uint8_t {
    NS_250 = 0x00,
    NS_500 = 0x01,
    US_1   = 0x02,
    US_1_5 = 0x03,
    US_2   = 0x04,
    US_2_5 = 0x05,
    US_3   = 0x06,
    US_3_5 = 0x07
};

/// Okamžik vzorkování zpětného napětí (BEMF).
enum class MP6602BemfSamplePoint : uint8_t {
    US_100           = 0x00,
    US_200           = 0x01,
    US_400           = 0x02,
    END_OF_ZERO_CURR = 0x03
};

/**
 * @brief Struktura chybových stavů MP6602 (registry FAULT a OCP).
 */
struct MP6602Faults {
    uint16_t raw_fault = 0;
    uint16_t raw_ocp   = 0;

    bool stall = false; ///< Zastavení/zablokování rotoru
    bool ola   = false; ///< Rozpojená zátěž můstek A
    bool olb   = false; ///< Rozpojená zátěž můstek B
    bool ocp   = false; ///< Nadproudová ochrana
    bool ots   = false; ///< Tepelné vypnutí (thermal shutdown)
    bool otw   = false; ///< Tepelné varování (thermal warning)
    bool ovp   = false; ///< Přepětí VIN
    bool vinuv = false; ///< Podpětí VIN
    bool vccuv = false; ///< Podpětí interního VCC / reset
    bool flt   = false; ///< Souhrnný fault bit

    bool ocp_ah = false; ///< Zkrat bridge A high-side
    bool ocp_al = false; ///< Zkrat bridge A low-side
    bool ocp_bh = false; ///< Zkrat bridge B high-side
    bool ocp_bl = false; ///< Zkrat bridge B low-side

    bool hasAnyFault() const {
        return stall || ola || olb || ocp || ots || otw || ovp || vinuv || vccuv || flt ||
               ocp_ah || ocp_al || ocp_bh || ocp_bl;
    }
};

/**
 * @brief Vysokoúrovňová konfigurace registrů CTRL, CTRL2 a ISET driveru MP6602.
 */
struct MP6602Config {
    MP6602AutoHoldTime    auto_hold       = MP6602AutoHoldTime::DISABLED;
    MP6602Toff            toff            = MP6602Toff::US_40;
    uint16_t              microsteps      = 8;
    bool                  dir_bit         = false;
    bool                  en_bit          = true;

    bool                  open_load_dis   = false;
    MP6602BemfSamplePoint bemf_sample     = MP6602BemfSamplePoint::END_OF_ZERO_CURR;
    bool                  unipolar_mode   = false; ///< false = bipolární motor (4 vodiče)
    MP6602BlankingTime    blanking_time   = MP6602BlankingTime::US_2;

    uint16_t              hold_current_mA = 1250; ///< Přídržný proud (krok 125 mA)
    uint16_t              run_current_mA  = 1250; ///< Pracovní proud (krok 125 mA)
};

/**
 * @brief Driver krokového motoru MPS MP6602 ovládaný přes 16bitové SPI rámce (MODE0).
 */
class MP6602Driver : public IStepperDriver {
public:
    MP6602Driver(uint32_t cs_pin, SPIClass& spi, uint32_t spi_freq_hz = 1000000UL);

    bool begin() override;
    bool setMicrostepping(uint16_t microsteps) override;
    uint16_t getMicrostepping() const override { return _microsteps; }
    bool setCurrent(uint16_t current_mA) override;
    void setName(const char* name) override;

    uint16_t readRegister(uint8_t reg_addr);
    void writeRegister(uint8_t reg_addr, uint16_t value);
    void clearFaults();

    /// Nastaví přídržný (hold) proud motoru v mA.
    bool setHoldCurrent(uint16_t current_mA);

    /// Přečte 8bitovou hodnotu BEMF z registru.
    uint8_t readBEMF();

    MP6602Faults getFaults();
    void logFaults(const char* tag = nullptr);
    MP6602Config getConfig();
    bool applyConfig(const MP6602Config& cfg);

private:
    uint32_t _cs;
    SPIClass& _spi;
    SPISettings _spi_settings;
    const char* _name = "MP6602";
    uint16_t _microsteps = 8;

    static uint8_t microstepsToCode(uint16_t microsteps, bool& valid);
    static uint16_t codeToMicrosteps(uint8_t code);
    static uint8_t currentToCode(uint16_t current_mA);
    static uint16_t codeToCurrent(uint8_t code);
};