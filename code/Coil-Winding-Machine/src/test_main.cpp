#include <Arduino.h>
#include <SPI.h>

// --- TVOJE DEFINICE PINŮ ---
constexpr uint32_t M2_STEP       = PA12; // Pro test jako GPIO_OUT
constexpr uint32_t M2_DIR        = PC5;  // GPIO_OUT
constexpr uint32_t M2_nSCS       = PC4;  // GPIO_OUT (CS2)

constexpr uint32_t STEP_SPI_SCK  = PC10; // SPI3_SCK
constexpr uint32_t STEP_SPI_MISO = PC11; // SPI3_MISO
constexpr uint32_t STEP_SPI_MOSI = PC12; // SPI3_MOSI
constexpr uint32_t MOTOR_EN      = PB7;  // GPIO_OUT (ENBL pin driveru)

SPIClass spi3(STEP_SPI_MOSI, STEP_SPI_MISO, STEP_SPI_SCK);

// --- POMOCNÉ FUNKCE PRO SPI (MP6602 = 16bit paket, MSB first, Mode 0) ---
uint16_t mp6602_transfer(uint16_t frame) {
    spi3.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
    digitalWrite(M2_nSCS, LOW);
    delayMicroseconds(2);
    uint16_t rx = spi3.transfer16(frame);
    delayMicroseconds(2);
    digitalWrite(M2_nSCS, HIGH);
    spi3.endTransaction();
    delayMicroseconds(10); // t10 / t15 rezerva
    return rx;
}

uint16_t mp6602_read(uint8_t regAddr) {
    // 3 bity adresa + 1 bit R/W (0 = read) + 12 bitů data
    uint16_t frame = ((uint16_t)(regAddr & 0x07) << 13);
    return mp6602_transfer(frame) & 0x0FFF;
}

void mp6602_write(uint8_t regAddr, uint16_t val) {
    // 3 bity adresa + 1 bit R/W (1 = write) + 12 bitů data
    uint16_t frame = ((uint16_t)(regAddr & 0x07) << 13) | (1u << 12) | (val & 0x0FFF);
    mp6602_transfer(frame);
}

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("\n=== MP6602 TEST START ===");

    // Nastavení GPIO
    pinMode(M2_STEP, OUTPUT);
    pinMode(M2_DIR, OUTPUT);
    pinMode(M2_nSCS, OUTPUT);
    pinMode(MOTOR_EN, OUTPUT);

    digitalWrite(M2_STEP, LOW);
    digitalWrite(M2_DIR, LOW);
    digitalWrite(M2_nSCS, HIGH);

    // DŮLEŽITÉ: ENBL = HIGH (1)
    digitalWrite(MOTOR_EN, HIGH);

    // Start SPI3
    spi3.begin();
    delay(10);

    // 1. Přečtení výchozích chyb
    uint16_t fault = mp6602_read(0x07);
    uint16_t ocp   = mp6602_read(0x06);
    Serial.printf("Pred cistenim -> FAULT: 0x%03X, OCP: 0x%03X\n", fault, ocp);

    // 2. Vymazání chyb (zápis 1 do chybových bitů)
    mp6602_write(0x06, 0x00F); // Vymazat OCP
    mp6602_write(0x07, 0x3BE); // Vymazat FAULT

    // 3. Konfigurace MP6602
    // CTRL (0x00): AH=000 (no hold), OT=100 (40us), MS=100 (1/16 step), DIR=0, STEP=0, EN=0
    // Protože MOTOR_EN=1 a EN=0 -> XOR = 1 -> VÝSTUPY POVOLENY!
    mp6602_write(0x00, 0x120);

    // CTRL2 (0x01): UNI=0 (BIPOLÁRNÍ režim!), BT=100 (2us), BES=11, OLDIS=0
    mp6602_write(0x01, 0x034);

    // ISET (0x02): IL=0x03 (500 mA), IS=0x07 (1000 mA)
    mp6602_write(0x02, 0x0C7);

    // 4. Ověření zápisu
    Serial.printf("CTRL : 0x%03X (ocekavano 0x120)\n", mp6602_read(0x00));
    Serial.printf("CTRL2: 0x%03X (ocekavano 0x034)\n", mp6602_read(0x01));
    Serial.printf("ISET : 0x%03X (ocekavano 0x0C7)\n", mp6602_read(0x02));
    Serial.printf("FAULT po nastaveni: 0x%03X\n", mp6602_read(0x07));
    Serial.println("Motor by mel nyni DRZET (klast odpor) a zacit se tocit...");
}

void loop() {
    // 1 otáčka (200 kroků * 16 mikrokroků = 3200 pulzů) dopředu
    Serial.println("Smer: VPRED");
    digitalWrite(M2_DIR, HIGH);
    for (int i = 0; i < 3200; i++) {
        digitalWrite(M2_STEP, HIGH);
        delayMicroseconds(10);   // min 1 us dle datasheetu
        digitalWrite(M2_STEP, LOW);
        delayMicroseconds(400);  // rychlost (vyšší číslo = pomalejší)
    }

    delay(500);

    // 1 otáčka dozadu
    Serial.println("Smer: VZAD");
    digitalWrite(M2_DIR, LOW);
    for (int i = 0; i < 3200; i++) {
        digitalWrite(M2_STEP, HIGH);
        delayMicroseconds(10);
        digitalWrite(M2_STEP, LOW);
        delayMicroseconds(400);
    }

    delay(500);
}