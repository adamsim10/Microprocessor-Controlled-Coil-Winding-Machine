#include <Arduino.h>
#include <SPI.h>
#include "HWConfig.h"
#include "Logger.h"

// Instance SPI2 podle pinů definovaných v HWConfig.h
// MOSI: PA11, MISO: PB14, SCK: PB13
SPIClass spi2(HWConfig::ENC_SPI_MOSI, HWConfig::ENC_SPI_MISO, HWConfig::ENC_SPI_SCK);

// Nastavení pro AS5048A: 1 MHz (max 10 MHz), MSB first, SPI Mode 1 (CPOL=0, CPHA=1)
const SPISettings as5048aSettings(1000000UL, MSBFIRST, SPI_MODE1);

// Registry a příkazy AS5048A
constexpr uint16_t AS5048A_REG_ANGLE       = 0x3FFF;
constexpr uint16_t AS5048A_REG_CLEAR_ERROR = 0x0001;
constexpr uint16_t AS5048A_CMD_READ        = 0x4000;

// Časování a tag pro Logger
constexpr uint32_t LOG_INTERVAL_MS = 500;
constexpr const char* LOG_TAG      = "AS5048A";
uint32_t lastLogTime = 0;

/**
 * Spočítá sudou paritu pro 16bitový příkaz AS5048A (MSB je paritní bit).
 */
uint16_t calcEvenParity(uint16_t value) {
    uint16_t cnt = 0;
    for (uint8_t i = 0; i < 15; i++) {
        if (value & (1U << i)) {
            cnt++;
        }
    }
    return (cnt & 0x01U) ? (value | 0x8000U) : (value & 0x7FFFU);
}

/**
 * Přečte 16bitový registr z AS5048A.
 * Vrací true, pokud čtení proběhlo bez chyby (EF bit == 0).
 */
bool readAS5048A(uint16_t reg, uint16_t &outValue) {
    uint16_t cmd = calcEvenParity(AS5048A_CMD_READ | (reg & 0x3FFFU));

    // 1. Odeslání příkazu ke čtení
    spi2.beginTransaction(as5048aSettings);
    digitalWrite(HWConfig::AS5048A_CS, LOW);
    spi2.transfer16(cmd);
    digitalWrite(HWConfig::AS5048A_CS, HIGH);
    spi2.endTransaction();

    // AS5048A vyžaduje min. 350 ns mezi přenosy
    delayMicroseconds(2);

    // 2. Vyčtení odpovědi (odesláním NOP / 0x0000)
    spi2.beginTransaction(as5048aSettings);
    digitalWrite(HWConfig::AS5048A_CS, LOW);
    uint16_t response = spi2.transfer16(0x0000);
    digitalWrite(HWConfig::AS5048A_CS, HIGH);
    spi2.endTransaction();

    // Kontrola Error Flag (bit 14)
    if (response & 0x4000U) {
        // Vymazání chyby pro příští čtení
        uint16_t clearCmd = calcEvenParity(AS5048A_CMD_READ | AS5048A_REG_CLEAR_ERROR);
        spi2.beginTransaction(as5048aSettings);
        digitalWrite(HWConfig::AS5048A_CS, LOW);
        spi2.transfer16(clearCmd);
        digitalWrite(HWConfig::AS5048A_CS, HIGH);
        spi2.endTransaction();
        return false;
    }

    // Spodních 14 bitů jsou samotná data
    outValue = response & 0x3FFFU;
    return true;
}

void setup() {
    Serial.begin(115200);
    delay(200);

    // Inicializace Loggeru na úroveň DEBUG
    Logger::begin(Serial, LogLevel::DEBUG);

    // Inicializace CS pinu pro AS5048A
    pinMode(HWConfig::AS5048A_CS, OUTPUT);
    digitalWrite(HWConfig::AS5048A_CS, HIGH);

    // Inicializace SPI2
    spi2.begin();

    Logger::info(LOG_TAG, "AS5048A na SPI2 inicializovan");
}

void loop() {
    uint32_t now = millis();

    if (now - lastLogTime >= LOG_INTERVAL_MS) {
        lastLogTime = now;

        uint16_t rawAngle = 0;
        if (readAS5048A(AS5048A_REG_ANGLE, rawAngle)) {
            float angleDeg = (static_cast<float>(rawAngle) * 360.0f) / 16384.0f;
            Logger::debug(LOG_TAG, "raw=%u | uhel=%.2f deg", rawAngle, angleDeg);
        } else {
            Logger::debug(LOG_TAG, "Chyba cteni (EF flag nastaven)");
        }
    }
}