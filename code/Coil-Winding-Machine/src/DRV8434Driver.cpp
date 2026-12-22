/**
 * @file DRV8434Driver.cpp
 * @brief Implementace SPI driveru pro krokový řadič Texas Instruments DRV8434S.
 */
#include "DRV8434Driver.h"
#include "Logger.h"
#include <cmath>
#include <cstdio>

namespace DRV8434 {
    /// Adresy interních registrů DRV8434S.
    namespace Reg {
        constexpr uint8_t FAULT = 0x00;
        constexpr uint8_t DIAG1 = 0x01;
        constexpr uint8_t DIAG2 = 0x02;
        constexpr uint8_t CTRL1 = 0x03;
        constexpr uint8_t CTRL2 = 0x04;
        constexpr uint8_t CTRL3 = 0x05;
        constexpr uint8_t CTRL4 = 0x06;
    }
    /// Formátování SPI příkazového bajtu.
    namespace SPI {
        constexpr uint8_t READ_BIT   = 0x40;
        constexpr uint8_t ADDR_MASK  = 0x1F;
        constexpr uint8_t ADDR_SHIFT = 1;
    }
    /// Bitové masky chybového registru FAULT.
    namespace FaultBits {
        constexpr uint8_t FAULT = 1u << 7;
        constexpr uint8_t SPI_E = 1u << 6;
        constexpr uint8_t UVLO  = 1u << 5;
        constexpr uint8_t CPUV  = 1u << 4;
        constexpr uint8_t OCP   = 1u << 3;
        constexpr uint8_t STL   = 1u << 2;
        constexpr uint8_t TF    = 1u << 1;
        constexpr uint8_t OLD   = 1u << 0;
    }
    /// Bitové masky a posuny řídicích registrů CTRL1–CTRL4.
    namespace Bits {
        constexpr uint8_t CTRL1_TRQ_DAC_SHIFT = 4;
        constexpr uint8_t CTRL1_TRQ_DAC_MASK  = 0x0F;
        constexpr uint8_t CTRL1_LOWER_MASK    = 0x0F;
        constexpr uint8_t CTRL1_TRQ_DAC_MAX   = 15;
        constexpr float   TRQ_DAC_STEP_RATIO  = 0.0625f; // 6.25 % na krok DAC

        constexpr uint8_t CTRL2_EN_OUT        = 0x80;
        constexpr uint8_t CTRL2_TOFF_SHIFT    = 3;
        constexpr uint8_t CTRL2_TOFF_MASK     = 0x03;
        constexpr uint8_t CTRL2_DECAY_MASK    = 0x07;
        constexpr uint8_t CTRL2_DECAY_RIPPLE  = 0x06;
        constexpr uint8_t CTRL2_DEFAULT_INIT  = CTRL2_EN_OUT | CTRL2_DECAY_RIPPLE;

        constexpr uint8_t CTRL3_SPI_DIR       = 1u << 7;
        constexpr uint8_t CTRL3_SPI_STEP      = 1u << 6;
        constexpr uint8_t CTRL3_MODE_MASK     = 0x0F;
        constexpr uint8_t CTRL3_UPPER_MASK    = 0xF0;

        constexpr uint8_t CTRL4_CLR_FLT       = 0x80;
    }
    /// Kódy mikrokrokování pro registr CTRL3.
    namespace Microstep {
        constexpr uint8_t FULL     = 0b0000;
        constexpr uint8_t HALF     = 0b0010;
        constexpr uint8_t STEP_4   = 0b0100;
        constexpr uint8_t STEP_8   = 0b0101;
        constexpr uint8_t STEP_16  = 0b0110;
        constexpr uint8_t STEP_32  = 0b0111;
        constexpr uint8_t STEP_64  = 0b1000;
        constexpr uint8_t STEP_128 = 0b1001;
        constexpr uint8_t STEP_256 = 0b1010;
    }
    namespace LogTag {
        constexpr size_t MAX_LEN = 24;
    }
}

DRV8434Driver::DRV8434Driver(uint32_t cs_pin, SPIClass& spi, float max_ifs_ma, uint32_t spi_freq_hz)
    : _cs(cs_pin), _spi(spi), _max_ifs_ma(max_ifs_ma), _spi_settings(spi_freq_hz, MSBFIRST, SPI_MODE1) {}

void DRV8434Driver::setName(const char* name) {
    if (name != nullptr) {
        _name = name;
    }
}

bool DRV8434Driver::begin() {
    char tag[DRV8434::LogTag::MAX_LEN];
    snprintf(tag, sizeof(tag), "%s/DRV", _name);

    Logger::debug(tag, "Inicializace CS pinu %lu", _cs);
    pinMode(_cs, OUTPUT);
    digitalWrite(_cs, HIGH);

    clearFaults();

    // Zápis výchozího nastavení CTRL2 a zpětné ověření SPI komunikace
    Logger::debug(tag, "Zapisuji CTRL2 = 0x%02X", DRV8434::Bits::CTRL2_DEFAULT_INIT);
    writeRegister(DRV8434::Reg::CTRL2, DRV8434::Bits::CTRL2_DEFAULT_INIT);

    uint8_t check = readRegister(DRV8434::Reg::CTRL2);
    if (check == DRV8434::Bits::CTRL2_DEFAULT_INIT) {
        Logger::info(tag, "DRV8434S init OK (CTRL2 = 0x%02X)", check);
        return true;
    } else {
        Logger::error(tag, "DRV8434S init FAIL (ocekavano 0x%02X, precteno 0x%02X)",
                      DRV8434::Bits::CTRL2_DEFAULT_INIT, check);
        return false;
    }
}

void DRV8434Driver::writeRegister(uint8_t reg_addr, uint8_t value) {
    char tag[DRV8434::LogTag::MAX_LEN];
    snprintf(tag, sizeof(tag), "%s/SPI", _name);

    uint8_t cmd = static_cast<uint8_t>((reg_addr & DRV8434::SPI::ADDR_MASK) << DRV8434::SPI::ADDR_SHIFT);
    Logger::debug(tag, "WRITE reg=0x%02X (cmd=0x%02X) val=0x%02X", reg_addr, cmd, value);

    _spi.beginTransaction(_spi_settings);
    digitalWrite(_cs, LOW);
    _spi.transfer(cmd);
    _spi.transfer(value);
    digitalWrite(_cs, HIGH);
    _spi.endTransaction();
}

uint8_t DRV8434Driver::readRegister(uint8_t reg_addr) {
    char tag[DRV8434::LogTag::MAX_LEN];
    snprintf(tag, sizeof(tag), "%s/SPI", _name);

    uint8_t cmd = DRV8434::SPI::READ_BIT |
                  static_cast<uint8_t>((reg_addr & DRV8434::SPI::ADDR_MASK) << DRV8434::SPI::ADDR_SHIFT);

    _spi.beginTransaction(_spi_settings);
    digitalWrite(_cs, LOW);
    _spi.transfer(cmd);
    uint8_t val = _spi.transfer(0x00);
    digitalWrite(_cs, HIGH);
    _spi.endTransaction();

    Logger::debug(tag, "READ reg=0x%02X (cmd=0x%02X) -> 0x%02X", reg_addr, cmd, val);
    return val;
}

void DRV8434Driver::clearFaults() {
    char tag[DRV8434::LogTag::MAX_LEN];
    snprintf(tag, sizeof(tag), "%s/DRV", _name);

    Logger::debug(tag, "Cisteni chyb (CLR_FLT)");
    uint8_t ctrl4 = readRegister(DRV8434::Reg::CTRL4);
    writeRegister(DRV8434::Reg::CTRL4, ctrl4 | DRV8434::Bits::CTRL4_CLR_FLT);
}

DRV8434Faults DRV8434Driver::getFaults() {
    DRV8434Faults f;
    f.raw_fault = readRegister(DRV8434::Reg::FAULT);
    f.raw_diag1 = readRegister(DRV8434::Reg::DIAG1);
    f.raw_diag2 = readRegister(DRV8434::Reg::DIAG2);

    f.fault_active = (f.raw_fault & DRV8434::FaultBits::FAULT) != 0;
    f.spi_error    = (f.raw_fault & DRV8434::FaultBits::SPI_E) != 0;
    f.uvlo         = (f.raw_fault & DRV8434::FaultBits::UVLO)  != 0;
    f.cpuv         = (f.raw_fault & DRV8434::FaultBits::CPUV)  != 0;
    f.ocp          = (f.raw_fault & DRV8434::FaultBits::OCP)   != 0;
    f.stl          = (f.raw_fault & DRV8434::FaultBits::STL)   != 0;
    f.tf           = (f.raw_fault & DRV8434::FaultBits::TF)    != 0;
    f.old          = (f.raw_fault & DRV8434::FaultBits::OLD)   != 0;
    return f;
}

void DRV8434Driver::logFaults(const char* tag) {
    char local_tag[DRV8434::LogTag::MAX_LEN];
    const char* use_tag = tag;
    if (use_tag == nullptr) {
        snprintf(local_tag, sizeof(local_tag), "%s/DRV", _name);
        use_tag = local_tag;
    }

    DRV8434Faults f = getFaults();
    if (!f.hasAnyFault()) {
        Logger::info(use_tag, "Zadne aktivni chyby (FAULT=0x%02X)", f.raw_fault);
        return;
    }

    Logger::error(use_tag, "Chyby DRV8434S [FAULT=0x%02X, DIAG1=0x%02X, DIAG2=0x%02X]:",
                  f.raw_fault, f.raw_diag1, f.raw_diag2);
    if (f.spi_error) Logger::error(use_tag, " - SPI_ERROR");
    if (f.uvlo)      Logger::error(use_tag, " - UVLO (podpeti VM)");
    if (f.cpuv)      Logger::error(use_tag, " - CPUV (podpeti charge pump)");
    if (f.ocp)       Logger::error(use_tag, " - OCP (nadproud / zkrat)");
    if (f.stl)       Logger::error(use_tag, " - STL (stall detection)");
    if (f.tf)        Logger::error(use_tag, " - TF (prehrati)");
    if (f.old)       Logger::error(use_tag, " - OLD (rozpojena civka)");
}

DRV8434Config DRV8434Driver::getConfig() {
    DRV8434Config cfg;
    uint8_t ctrl1 = readRegister(DRV8434::Reg::CTRL1);
    uint8_t ctrl2 = readRegister(DRV8434::Reg::CTRL2);
    uint8_t ctrl3 = readRegister(DRV8434::Reg::CTRL3);

    cfg.trq_dac_raw = (ctrl1 >> DRV8434::Bits::CTRL1_TRQ_DAC_SHIFT) & DRV8434::Bits::CTRL1_TRQ_DAC_MASK;
    cfg.en_out      = (ctrl2 & DRV8434::Bits::CTRL2_EN_OUT) != 0;
    cfg.toff        = static_cast<DRV8434Toff>((ctrl2 >> DRV8434::Bits::CTRL2_TOFF_SHIFT) & DRV8434::Bits::CTRL2_TOFF_MASK);
    cfg.decay_mode  = static_cast<DRV8434DecayMode>(ctrl2 & DRV8434::Bits::CTRL2_DECAY_MASK);

    uint8_t mode_code       = ctrl3 & DRV8434::Bits::CTRL3_MODE_MASK;
    cfg.microsteps          = codeToMicrosteps(mode_code);
    _microsteps             = cfg.microsteps;
    cfg.enable_spi_step_dir = ((ctrl3 & (DRV8434::Bits::CTRL3_SPI_DIR | DRV8434::Bits::CTRL3_SPI_STEP)) != 0);
    return cfg;
}

bool DRV8434Driver::applyConfig(const DRV8434Config& cfg) {
    char tag[DRV8434::LogTag::MAX_LEN];
    snprintf(tag, sizeof(tag), "%s/DRV", _name);

    bool valid_ms = false;
    uint8_t mode_code = microstepsToCode(cfg.microsteps, valid_ms);
    if (!valid_ms) {
        Logger::error(tag, "applyConfig: neplatne mikrokrokovani %u", cfg.microsteps);
        return false;
    }

    _microsteps = cfg.microsteps;

    uint8_t dac_clamped = (cfg.trq_dac_raw > DRV8434::Bits::CTRL1_TRQ_DAC_MAX)
                              ? DRV8434::Bits::CTRL1_TRQ_DAC_MAX
                              : cfg.trq_dac_raw;

    uint8_t ctrl1 = readRegister(DRV8434::Reg::CTRL1);
    ctrl1 &= DRV8434::Bits::CTRL1_LOWER_MASK;
    ctrl1 |= static_cast<uint8_t>(dac_clamped << DRV8434::Bits::CTRL1_TRQ_DAC_SHIFT);
    writeRegister(DRV8434::Reg::CTRL1, ctrl1);

    uint8_t ctrl2 = 0;
    if (cfg.en_out) {
        ctrl2 |= DRV8434::Bits::CTRL2_EN_OUT;
    }
    ctrl2 |= static_cast<uint8_t>((static_cast<uint8_t>(cfg.toff) & DRV8434::Bits::CTRL2_TOFF_MASK)
                                  << DRV8434::Bits::CTRL2_TOFF_SHIFT);
    ctrl2 |= static_cast<uint8_t>(static_cast<uint8_t>(cfg.decay_mode) & DRV8434::Bits::CTRL2_DECAY_MASK);
    writeRegister(DRV8434::Reg::CTRL2, ctrl2);

    uint8_t ctrl3 = readRegister(DRV8434::Reg::CTRL3);
    ctrl3 &= static_cast<uint8_t>(~(DRV8434::Bits::CTRL3_SPI_DIR | DRV8434::Bits::CTRL3_SPI_STEP | DRV8434::Bits::CTRL3_MODE_MASK));
    if (cfg.enable_spi_step_dir) {
        ctrl3 |= (DRV8434::Bits::CTRL3_SPI_DIR | DRV8434::Bits::CTRL3_SPI_STEP);
    }
    ctrl3 |= mode_code;
    writeRegister(DRV8434::Reg::CTRL3, ctrl3);

    Logger::info(tag, "applyConfig OK (CTRL1=0x%02X, CTRL2=0x%02X, CTRL3=0x%02X)", ctrl1, ctrl2, ctrl3);
    return true;
}

uint8_t DRV8434Driver::microstepsToCode(uint16_t microsteps, bool& valid) {
    valid = true;
    switch (microsteps) {
        case 1:   return DRV8434::Microstep::FULL;
        case 2:   return DRV8434::Microstep::HALF;
        case 4:   return DRV8434::Microstep::STEP_4;
        case 8:   return DRV8434::Microstep::STEP_8;
        case 16:  return DRV8434::Microstep::STEP_16;
        case 32:  return DRV8434::Microstep::STEP_32;
        case 64:  return DRV8434::Microstep::STEP_64;
        case 128: return DRV8434::Microstep::STEP_128;
        case 256: return DRV8434::Microstep::STEP_256;
        default:
            valid = false;
            return 0;
    }
}

uint16_t DRV8434Driver::codeToMicrosteps(uint8_t code) {
    switch (code) {
        case DRV8434::Microstep::FULL:     return 1;
        case DRV8434::Microstep::HALF:     return 2;
        case DRV8434::Microstep::STEP_4:   return 4;
        case DRV8434::Microstep::STEP_8:   return 8;
        case DRV8434::Microstep::STEP_16:  return 16;
        case DRV8434::Microstep::STEP_32:  return 32;
        case DRV8434::Microstep::STEP_64:  return 64;
        case DRV8434::Microstep::STEP_128: return 128;
        case DRV8434::Microstep::STEP_256: return 256;
        default:                           return 0;
    }
}

bool DRV8434Driver::setMicrostepping(uint16_t microsteps) {
    char tag[DRV8434::LogTag::MAX_LEN];
    snprintf(tag, sizeof(tag), "%s/DRV", _name);

    bool valid = false;
    uint8_t mode = microstepsToCode(microsteps, valid);
    if (!valid) {
        Logger::error(tag, "Neplatne mikrokrokovani: %u", microsteps);
        return false;
    }

    _microsteps = microsteps;
    uint8_t ctrl3 = readRegister(DRV8434::Reg::CTRL3);
    ctrl3 &= DRV8434::Bits::CTRL3_UPPER_MASK;
    ctrl3 |= mode;
    writeRegister(DRV8434::Reg::CTRL3, ctrl3);
    Logger::info(tag, "Microstepping %u (CTRL3 = 0x%02X)", microsteps, ctrl3);
    return true;
}

bool DRV8434Driver::setCurrent(uint16_t current_mA) {
    char tag[DRV8434::LogTag::MAX_LEN];
    snprintf(tag, sizeof(tag), "%s/DRV", _name);

    if (_max_ifs_ma <= 0.0f) {
        Logger::error(tag, "Neplatne _max_ifs_ma: %.1f", _max_ifs_ma);
        return false;
    }

    float clamped_mA = static_cast<float>(current_mA);
    if (clamped_mA > _max_ifs_ma) {
        Logger::warn(tag, "Proud %u mA omezen na max %.0f mA", current_mA, _max_ifs_ma);
        clamped_mA = _max_ifs_ma;
    }

    // Převod mA na hodnotu TRQ_DAC (0 = 100 % proudu, 15 = 6.25 % proudu)
    float ratio = clamped_mA / _max_ifs_ma;
    int dac_val = static_cast<int>(std::round((1.0f - ratio) / DRV8434::Bits::TRQ_DAC_STEP_RATIO));
    if (dac_val < 0) dac_val = 0;
    if (dac_val > DRV8434::Bits::CTRL1_TRQ_DAC_MAX) dac_val = DRV8434::Bits::CTRL1_TRQ_DAC_MAX;

    uint8_t ctrl1 = readRegister(DRV8434::Reg::CTRL1);
    ctrl1 &= DRV8434::Bits::CTRL1_LOWER_MASK;
    ctrl1 |= static_cast<uint8_t>(dac_val << DRV8434::Bits::CTRL1_TRQ_DAC_SHIFT);
    writeRegister(DRV8434::Reg::CTRL1, ctrl1);
    Logger::info(tag, "Proud %u mA (DAC=%d, CTRL1=0x%02X)", current_mA, dac_val, ctrl1);
    return true;
}