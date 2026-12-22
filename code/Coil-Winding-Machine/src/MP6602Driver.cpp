/**
 * @file MP6602Driver.cpp
 * @brief Implementace SPI driveru (16bitové rámce) pro krokový řadič MPS MP6602.
 */
#include "MP6602Driver.h"
#include "Logger.h"
#include <cmath>
#include <cstdio>

namespace MP6602 {
    /// Adresy 12bitových registrů MP6602.
    namespace Reg {
        constexpr uint8_t CTRL  = 0x00;
        constexpr uint8_t CTRL2 = 0x01;
        constexpr uint8_t ISET  = 0x02;
        constexpr uint8_t STALL = 0x03;
        constexpr uint8_t BEMF  = 0x04;
        constexpr uint8_t TSTP  = 0x05;
        constexpr uint8_t OCP   = 0x06;
        constexpr uint8_t FAULT = 0x07;
    }
    /// Formátování 16bitového SPI rámce (3 bity adresa, 1 bit R/W, 12 bitů data).
    namespace SPI {
        constexpr uint16_t WRITE_BIT  = 1u << 12;
        constexpr uint8_t  ADDR_MASK  = 0x07;
        constexpr uint8_t  ADDR_SHIFT = 13;
        constexpr uint16_t DATA_MASK  = 0x0FFF;
    }
    namespace CtrlBits {
        constexpr uint16_t AH_SHIFT   = 9;
        constexpr uint16_t AH_MASK    = 0x07;
        constexpr uint16_t OT_SHIFT   = 6;
        constexpr uint16_t OT_MASK    = 0x07;
        constexpr uint16_t MS_SHIFT   = 3;
        constexpr uint16_t MS_MASK    = 0x07;
        constexpr uint16_t DIR_BIT    = 1u << 2;
        constexpr uint16_t STEP_BIT   = 1u << 1;
        constexpr uint16_t EN_BIT     = 1u << 0;
    }
    namespace Ctrl2Bits {
        constexpr uint16_t OLDIS_BIT  = 1u << 6;
        constexpr uint16_t BES_SHIFT  = 4;
        constexpr uint16_t BES_MASK   = 0x03;
        constexpr uint16_t UNI_BIT    = 1u << 3;
        constexpr uint16_t BT_SHIFT   = 0;
        constexpr uint16_t BT_MASK    = 0x07;
    }
    namespace IsetBits {
        constexpr uint16_t IL_SHIFT   = 6;
        constexpr uint16_t IL_MASK    = 0x3F;
        constexpr uint16_t IS_SHIFT   = 0;
        constexpr uint16_t IS_MASK    = 0x3F;
        constexpr uint8_t  CODE_MAX   = 0x1F;
        constexpr uint16_t STEP_MA    = 125; ///< Krok nastavení proudu: 125 mA
    }
    namespace BemfBits {
        constexpr uint16_t DATA_MASK  = 0x00FF;
    }
    namespace OcpBits {
        constexpr uint16_t OCPAH      = 1u << 3;
        constexpr uint16_t OCPAL      = 1u << 2;
        constexpr uint16_t OCPBH      = 1u << 1;
        constexpr uint16_t OCPBL      = 1u << 0;
        constexpr uint16_t ALL_MASK   = OCPAH | OCPAL | OCPBH | OCPBL;
    }
    namespace FaultBits {
        constexpr uint16_t STALL      = 1u << 9;
        constexpr uint16_t OLA        = 1u << 8;
        constexpr uint16_t OLB        = 1u << 7;
        constexpr uint16_t OCP        = 1u << 6;
        constexpr uint16_t OTS        = 1u << 5;
        constexpr uint16_t OTW        = 1u << 4;
        constexpr uint16_t OVP        = 1u << 3;
        constexpr uint16_t VINUV      = 1u << 2;
        constexpr uint16_t VCCUV      = 1u << 1;
        constexpr uint16_t FLT        = 1u << 0;
        constexpr uint16_t CLEAR_MASK = STALL | OLA | OLB | OTS | OTW | OVP | VINUV | VCCUV;
    }
    namespace LogTag {
        constexpr size_t MAX_LEN = 24;
    }
}

MP6602Driver::MP6602Driver(uint32_t cs_pin, SPIClass& spi, uint32_t spi_freq_hz)
    : _cs(cs_pin), _spi(spi), _spi_settings(spi_freq_hz, MSBFIRST, SPI_MODE0) {}

void MP6602Driver::setName(const char* name) {
    if (name != nullptr) {
        _name = name;
    }
}

bool MP6602Driver::begin() {
    char tag[MP6602::LogTag::MAX_LEN];
    snprintf(tag, sizeof(tag), "%s/DRV", _name);

    Logger::debug(tag, "Inicializace CS pinu %lu", _cs);
    pinMode(_cs, OUTPUT);
    digitalWrite(_cs, HIGH);

    clearFaults();

    // Povolení výstupů nastavením EN_BIT v registru CTRL a ověření zpětným čtením
    uint16_t ctrl = readRegister(MP6602::Reg::CTRL);
    ctrl |= MP6602::CtrlBits::EN_BIT;
    writeRegister(MP6602::Reg::CTRL, ctrl);

    uint16_t check = readRegister(MP6602::Reg::CTRL);
    if ((check & MP6602::CtrlBits::EN_BIT) != 0) {
        _microsteps = codeToMicrosteps((check >> MP6602::CtrlBits::MS_SHIFT) & MP6602::CtrlBits::MS_MASK);
        Logger::info(tag, "MP6602 init OK (CTRL=0x%03X, microsteps=%u)", check, _microsteps);
        return true;
    }

    Logger::error(tag, "MP6602 init FAIL (CTRL=0x%03X)", check);
    return false;
}

void MP6602Driver::writeRegister(uint8_t reg_addr, uint16_t value) {
    char tag[MP6602::LogTag::MAX_LEN];
    snprintf(tag, sizeof(tag), "%s/SPI", _name);

    uint16_t frame = static_cast<uint16_t>(((reg_addr & MP6602::SPI::ADDR_MASK) << MP6602::SPI::ADDR_SHIFT) |
                                           MP6602::SPI::WRITE_BIT |
                                           (value & MP6602::SPI::DATA_MASK));
    Logger::debug(tag, "WRITE reg=0x%02X val=0x%03X (frame=0x%04X)", reg_addr, value & MP6602::SPI::DATA_MASK, frame);

    _spi.beginTransaction(_spi_settings);
    digitalWrite(_cs, LOW);
    _spi.transfer16(frame);
    digitalWrite(_cs, HIGH);
    _spi.endTransaction();
}

uint16_t MP6602Driver::readRegister(uint8_t reg_addr) {
    char tag[MP6602::LogTag::MAX_LEN];
    snprintf(tag, sizeof(tag), "%s/SPI", _name);

    uint16_t frame = static_cast<uint16_t>((reg_addr & MP6602::SPI::ADDR_MASK) << MP6602::SPI::ADDR_SHIFT);

    _spi.beginTransaction(_spi_settings);
    digitalWrite(_cs, LOW);
    uint16_t raw = _spi.transfer16(frame);
    digitalWrite(_cs, HIGH);
    _spi.endTransaction();

    uint16_t val = raw & MP6602::SPI::DATA_MASK;
    Logger::debug(tag, "READ reg=0x%02X (frame=0x%04X) -> 0x%03X", reg_addr, frame, val);
    return val;
}

void MP6602Driver::clearFaults() {
    char tag[MP6602::LogTag::MAX_LEN];
    snprintf(tag, sizeof(tag), "%s/DRV", _name);

    Logger::debug(tag, "Cisteni chyb (OCP + FAULT)");
    writeRegister(MP6602::Reg::OCP, MP6602::OcpBits::ALL_MASK);
    writeRegister(MP6602::Reg::FAULT, MP6602::FaultBits::CLEAR_MASK);
}

uint8_t MP6602Driver::readBEMF() {
    return static_cast<uint8_t>(readRegister(MP6602::Reg::BEMF) & MP6602::BemfBits::DATA_MASK);
}

MP6602Faults MP6602Driver::getFaults() {
    MP6602Faults f;
    f.raw_fault = readRegister(MP6602::Reg::FAULT);
    f.raw_ocp   = readRegister(MP6602::Reg::OCP);

    f.stall = (f.raw_fault & MP6602::FaultBits::STALL) != 0;
    f.ola   = (f.raw_fault & MP6602::FaultBits::OLA)   != 0;
    f.olb   = (f.raw_fault & MP6602::FaultBits::OLB)   != 0;
    f.ocp   = (f.raw_fault & MP6602::FaultBits::OCP)   != 0;
    f.ots   = (f.raw_fault & MP6602::FaultBits::OTS)   != 0;
    f.otw   = (f.raw_fault & MP6602::FaultBits::OTW)   != 0;
    f.ovp   = (f.raw_fault & MP6602::FaultBits::OVP)   != 0;
    f.vinuv = (f.raw_fault & MP6602::FaultBits::VINUV) != 0;
    f.vccuv = (f.raw_fault & MP6602::FaultBits::VCCUV) != 0;
    f.flt   = (f.raw_fault & MP6602::FaultBits::FLT)   != 0;

    f.ocp_ah = (f.raw_ocp & MP6602::OcpBits::OCPAH) != 0;
    f.ocp_al = (f.raw_ocp & MP6602::OcpBits::OCPAL) != 0;
    f.ocp_bh = (f.raw_ocp & MP6602::OcpBits::OCPBH) != 0;
    f.ocp_bl = (f.raw_ocp & MP6602::OcpBits::OCPBL) != 0;
    return f;
}

void MP6602Driver::logFaults(const char* tag) {
    char local_tag[MP6602::LogTag::MAX_LEN];
    const char* use_tag = tag;
    if (use_tag == nullptr) {
        snprintf(local_tag, sizeof(local_tag), "%s/DRV", _name);
        use_tag = local_tag;
    }

    MP6602Faults f = getFaults();
    if (!f.hasAnyFault()) {
        Logger::info(use_tag, "Zadne aktivni chyby (FAULT=0x%03X)", f.raw_fault);
        return;
    }

    Logger::error(use_tag, "Chyby MP6602 [FAULT=0x%03X, OCP=0x%03X]:", f.raw_fault, f.raw_ocp);
    if (f.stall)  Logger::error(use_tag, " - STALL (rotor stall)");
    if (f.ola)    Logger::error(use_tag, " - OLA (open load bridge A)");
    if (f.olb)    Logger::error(use_tag, " - OLB (open load bridge B)");
    if (f.ots)    Logger::error(use_tag, " - OTS (thermal shutdown)");
    if (f.otw)    Logger::error(use_tag, " - OTW (thermal warning)");
    if (f.ovp)    Logger::error(use_tag, " - OVP (prepeti VIN)");
    if (f.vinuv)  Logger::error(use_tag, " - VINUV (podpeti VIN)");
    if (f.vccuv)  Logger::error(use_tag, " - VCCUV (podpeti VCC / reset)");
    if (f.ocp_ah) Logger::error(use_tag, " - OCP_AH (bridge A HS zkrat)");
    if (f.ocp_al) Logger::error(use_tag, " - OCP_AL (bridge A LS zkrat)");
    if (f.ocp_bh) Logger::error(use_tag, " - OCP_BH (bridge B HS zkrat)");
    if (f.ocp_bl) Logger::error(use_tag, " - OCP_BL (bridge B LS zkrat)");
}

MP6602Config MP6602Driver::getConfig() {
    MP6602Config cfg;
    uint16_t ctrl  = readRegister(MP6602::Reg::CTRL);
    uint16_t ctrl2 = readRegister(MP6602::Reg::CTRL2);
    uint16_t iset  = readRegister(MP6602::Reg::ISET);

    cfg.auto_hold  = static_cast<MP6602AutoHoldTime>((ctrl >> MP6602::CtrlBits::AH_SHIFT) & MP6602::CtrlBits::AH_MASK);
    cfg.toff       = static_cast<MP6602Toff>((ctrl >> MP6602::CtrlBits::OT_SHIFT) & MP6602::CtrlBits::OT_MASK);
    cfg.microsteps = codeToMicrosteps((ctrl >> MP6602::CtrlBits::MS_SHIFT) & MP6602::CtrlBits::MS_MASK);
    _microsteps    = cfg.microsteps;
    cfg.dir_bit    = (ctrl & MP6602::CtrlBits::DIR_BIT) != 0;
    cfg.en_bit     = (ctrl & MP6602::CtrlBits::EN_BIT) != 0;

    cfg.open_load_dis = (ctrl2 & MP6602::Ctrl2Bits::OLDIS_BIT) != 0;
    cfg.bemf_sample   = static_cast<MP6602BemfSamplePoint>((ctrl2 >> MP6602::Ctrl2Bits::BES_SHIFT) & MP6602::Ctrl2Bits::BES_MASK);
    cfg.unipolar_mode = (ctrl2 & MP6602::Ctrl2Bits::UNI_BIT) != 0;
    cfg.blanking_time = static_cast<MP6602BlankingTime>((ctrl2 >> MP6602::Ctrl2Bits::BT_SHIFT) & MP6602::Ctrl2Bits::BT_MASK);

    cfg.hold_current_mA = codeToCurrent((iset >> MP6602::IsetBits::IL_SHIFT) & MP6602::IsetBits::IL_MASK);
    cfg.run_current_mA  = codeToCurrent((iset >> MP6602::IsetBits::IS_SHIFT) & MP6602::IsetBits::IS_MASK);
    return cfg;
}

bool MP6602Driver::applyConfig(const MP6602Config& cfg) {
    char tag[MP6602::LogTag::MAX_LEN];
    snprintf(tag, sizeof(tag), "%s/DRV", _name);

    bool valid_ms = false;
    uint8_t ms_code = microstepsToCode(cfg.microsteps, valid_ms);
    if (!valid_ms) {
        Logger::error(tag, "applyConfig: neplatne mikrokrokovani %u", cfg.microsteps);
        return false;
    }

    _microsteps = cfg.microsteps;

    uint16_t ctrl = 0;
    ctrl |= static_cast<uint16_t>((static_cast<uint8_t>(cfg.auto_hold) & MP6602::CtrlBits::AH_MASK) << MP6602::CtrlBits::AH_SHIFT);
    ctrl |= static_cast<uint16_t>((static_cast<uint8_t>(cfg.toff) & MP6602::CtrlBits::OT_MASK) << MP6602::CtrlBits::OT_SHIFT);
    ctrl |= static_cast<uint16_t>((ms_code & MP6602::CtrlBits::MS_MASK) << MP6602::CtrlBits::MS_SHIFT);
    if (cfg.dir_bit) ctrl |= MP6602::CtrlBits::DIR_BIT;
    if (cfg.en_bit)  ctrl |= MP6602::CtrlBits::EN_BIT;
    writeRegister(MP6602::Reg::CTRL, ctrl);

    uint16_t ctrl2 = 0;
    if (cfg.open_load_dis) ctrl2 |= MP6602::Ctrl2Bits::OLDIS_BIT;
    ctrl2 |= static_cast<uint16_t>((static_cast<uint8_t>(cfg.bemf_sample) & MP6602::Ctrl2Bits::BES_MASK) << MP6602::Ctrl2Bits::BES_SHIFT);
    if (cfg.unipolar_mode) ctrl2 |= MP6602::Ctrl2Bits::UNI_BIT;
    ctrl2 |= static_cast<uint16_t>((static_cast<uint8_t>(cfg.blanking_time) & MP6602::Ctrl2Bits::BT_MASK) << MP6602::Ctrl2Bits::BT_SHIFT);
    writeRegister(MP6602::Reg::CTRL2, ctrl2);

    uint8_t il_code = currentToCode(cfg.hold_current_mA);
    uint8_t is_code = currentToCode(cfg.run_current_mA);
    uint16_t iset = static_cast<uint16_t>((il_code << MP6602::IsetBits::IL_SHIFT) |
                                          (is_code << MP6602::IsetBits::IS_SHIFT));
    writeRegister(MP6602::Reg::ISET, iset);

    Logger::info(tag, "applyConfig OK (CTRL=0x%03X, CTRL2=0x%03X, ISET=0x%03X)", ctrl, ctrl2, iset);
    return true;
}

uint8_t MP6602Driver::microstepsToCode(uint16_t microsteps, bool& valid) {
    valid = true;
    switch (microsteps) {
        case 1:  return 0b000;
        case 2:  return 0b001;
        case 4:  return 0b010;
        case 8:  return 0b011;
        case 16: return 0b100;
        case 32: return 0b101;
        default:
            valid = false;
            return 0;
    }
}

uint16_t MP6602Driver::codeToMicrosteps(uint8_t code) {
    switch (code) {
        case 0b000: return 1;
        case 0b001: return 2;
        case 0b010: return 4;
        case 0b011: return 8;
        case 0b100: return 16;
        case 0b101: return 32;
        default:    return 0;
    }
}

uint8_t MP6602Driver::currentToCode(uint16_t current_mA) {
    if (current_mA <= MP6602::IsetBits::STEP_MA) {
        return 0;
    }
    int code = static_cast<int>(std::round(static_cast<float>(current_mA) / MP6602::IsetBits::STEP_MA)) - 1;
    if (code < 0) code = 0;
    if (code > MP6602::IsetBits::CODE_MAX) code = MP6602::IsetBits::CODE_MAX;
    return static_cast<uint8_t>(code);
}

uint16_t MP6602Driver::codeToCurrent(uint8_t code) {
    return static_cast<uint16_t>((code + 1) * MP6602::IsetBits::STEP_MA);
}

bool MP6602Driver::setMicrostepping(uint16_t microsteps) {
    char tag[MP6602::LogTag::MAX_LEN];
    snprintf(tag, sizeof(tag), "%s/DRV", _name);

    bool valid = false;
    uint8_t ms_code = microstepsToCode(microsteps, valid);
    if (!valid) {
        Logger::error(tag, "Neplatne mikrokrokovani: %u (povoleno 1,2,4,8,16,32)", microsteps);
        return false;
    }

    _microsteps = microsteps;
    uint16_t ctrl = readRegister(MP6602::Reg::CTRL);
    ctrl &= static_cast<uint16_t>(~(MP6602::CtrlBits::MS_MASK << MP6602::CtrlBits::MS_SHIFT));
    ctrl |= static_cast<uint16_t>(ms_code << MP6602::CtrlBits::MS_SHIFT);
    writeRegister(MP6602::Reg::CTRL, ctrl);
    Logger::info(tag, "Microstepping %u (CTRL=0x%03X)", microsteps, ctrl);
    return true;
}

bool MP6602Driver::setCurrent(uint16_t current_mA) {
    char tag[MP6602::LogTag::MAX_LEN];
    snprintf(tag, sizeof(tag), "%s/DRV", _name);

    uint8_t is_code = currentToCode(current_mA);
    uint16_t iset = readRegister(MP6602::Reg::ISET);
    iset &= static_cast<uint16_t>(~(MP6602::IsetBits::IS_MASK << MP6602::IsetBits::IS_SHIFT));
    iset |= static_cast<uint16_t>(is_code << MP6602::IsetBits::IS_SHIFT);
    writeRegister(MP6602::Reg::ISET, iset);
    Logger::info(tag, "Run proud %u mA (IS=0x%02X, ISET=0x%03X)", codeToCurrent(is_code), is_code, iset);
    return true;
}

bool MP6602Driver::setHoldCurrent(uint16_t current_mA) {
    char tag[MP6602::LogTag::MAX_LEN];
    snprintf(tag, sizeof(tag), "%s/DRV", _name);

    uint8_t il_code = currentToCode(current_mA);
    uint16_t iset = readRegister(MP6602::Reg::ISET);
    iset &= static_cast<uint16_t>(~(MP6602::IsetBits::IL_MASK << MP6602::IsetBits::IL_SHIFT));
    iset |= static_cast<uint16_t>(il_code << MP6602::IsetBits::IL_SHIFT);
    writeRegister(MP6602::Reg::ISET, iset);
    Logger::info(tag, "Hold proud %u mA (IL=0x%02X, ISET=0x%03X)", codeToCurrent(il_code), il_code, iset);
    return true;
}