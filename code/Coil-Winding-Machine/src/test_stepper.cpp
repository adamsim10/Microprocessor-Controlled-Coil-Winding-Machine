/**
 * @file test_stepper.cpp
 * @brief Testovací vstupní bod pro krokové motory (WINDER na DRV8434S + TRAVERSE na MP6602).
 *
 * V PlatformIO se kompiluje místo main.cpp a test_bldc.cpp pomocí build_src_filter.
 */
#include <Arduino.h>
#include "Logger.h"
#include "Drivers.h"
#include "LinearAxis.h"
#include "RadialAxis.h"
#include "HWConfig.h"

/// Parametry testovací aplikace na jednom místě pro snadné ladění.
namespace AppConfig {
    constexpr uint32_t SERIAL_BAUD        = 115200UL;
    constexpr double   WINDER_STEPS_REV   = 200.0;
    constexpr double   WINDER_RADIUS_MM   = 25.0;
    constexpr double   WINDER_ACCEL_SPS2  = 1600;
    constexpr double   WINDER_SPEED_RPM   = 2000;
    constexpr uint16_t WINDER_CURRENT_MA  = 1000;
    constexpr uint16_t WINDER_MICROSTEPS  = 16;
    constexpr double   TRIGGER_DEG_1      = 180.0 * 100;
    constexpr double   TRIGGER_DEG_2      = 360.0 * 100;
    constexpr uint32_t TRIGGER_ITER_LIMIT = 100;
    constexpr uint32_t STATUS_LOG_MS      = 1000UL;

    constexpr double   TRAVERSE_STEPS_REV   = 200.0;
    constexpr double   TRAVERSE_LEAD_MM_REV = 8.0;
}

// Instance pro osu WINDER (DRV8434S)
DRV8434Driver drv1(HWConfig::M1_nSCS, HWConfig::spi3, HWConfig::DRV8434_MAX_IFS_MA, HWConfig::STEP_SPI_FREQ_HZ);
HardwareTimerPWM pwm1(
    HWConfig::M1_STEP_CFG.tim,
    HWConfig::M1_STEP_CFG.pin,
    HWConfig::M1_STEP_CFG.channel,
    HWConfig::M1_STEP_CFG.af
);
RadialAxis radMotor("WINDER", drv1, pwm1, HWConfig::M1_DIR, AppConfig::WINDER_STEPS_REV, AppConfig::WINDER_RADIUS_MM);

// Instance pro osu TRAVERSE (MP6602)
MP6602Driver mp1(HWConfig::M2_nSCS, HWConfig::spi3, HWConfig::STEP_SPI_FREQ_HZ);
HardwareTimerPWM pwm2(
    HWConfig::M2_STEP_CFG.tim,
    HWConfig::M2_STEP_CFG.pin,
    HWConfig::M2_STEP_CFG.channel,
    HWConfig::M2_STEP_CFG.af
);
LinearAxis traverse("TRAVERSE", mp1, pwm2, HWConfig::M2_DIR, AppConfig::TRAVERSE_STEPS_REV, AppConfig::TRAVERSE_LEAD_MM_REV, HWConfig::END_LIN);
uint32_t last_status_ms = 0;

// --- Ukázkové callbacky (volají se bezpečně v update(), mimo ISR) ---
void onAngleTrigger(const AxisEvent& ev) {
    Logger::info(ev.name, "Trigger pozice! %.1f deg (%ld kroku), smer=%s, iter=%lu",
             ev.units, static_cast<long>(ev.steps), ev.forward ? "FWD" : "REV", ev.iteration);
}

void onIterationTrigger(const AxisEvent& ev) {
    Logger::info(ev.name, "Dosazena iterace %lu! Menim smer...", ev.iteration);
    radMotor.resetDirectionChangeCount();
}

void onHomingDone(const AxisEvent& ev) {
    Logger::info(ev.name, "Homing hotov, aktualni pozice: %.1f deg", ev.units);
}

void setup() {
    Serial.begin(AppConfig::SERIAL_BAUD);
    delay(200); // krátká pauza pro ustálení sériové linky po resetu
    Serial.println();
    Serial.println("=== Coil Winding Machine - STM32G491RE ===");
    Logger::begin(Serial, LogLevel::DEBUG);

    // 1. Povolení driverů (nSLEEP / EN)
    pinMode(HWConfig::MOTOR_EN, OUTPUT);
    digitalWrite(HWConfig::MOTOR_EN, HIGH);
    Logger::info("MAIN", "MOTOR_EN (pin %lu) -> HIGH", HWConfig::MOTOR_EN);

    // 2. SPI3 sběrnice
    HWConfig::spi3.begin();
    Logger::info("MAIN", "SPI3 init OK (SCK=%lu, MISO=%lu, MOSI=%lu)",
                 HWConfig::STEP_SPI_SCK, HWConfig::STEP_SPI_MISO, HWConfig::STEP_SPI_MOSI);

    // =========================================================================
    // 3. WINDER (DRV8434S)
    // =========================================================================
    Logger::info("MAIN", "--- Inicializace WINDER (DRV8434S) ---");
    radMotor.begin();
    pwm1.attachStepCallback([]() { radMotor.registerStep(); });

    // Výpis případných chyb před startem a jejich smazání
    drv1.logFaults(radMotor.getName());
    drv1.clearFaults();

    DRV8434Config cfg = drv1.getConfig();
    cfg.en_out              = true;
    cfg.decay_mode          = DRV8434DecayMode::SMART_TUNE_RIPPLE_CONTROL;
    cfg.toff                = DRV8434Toff::US_7;
    cfg.microsteps          = AppConfig::WINDER_MICROSTEPS;
    cfg.enable_spi_step_dir = false;
    bool w_ok = drv1.applyConfig(cfg);
    drv1.setCurrent(AppConfig::WINDER_CURRENT_MA);

    // Zpětné přečtení pro ověření komunikace
    DRV8434Config w_check = drv1.getConfig();
    Logger::info(radMotor.getName(), "Config %s | en_out=%d, microsteps=%u, trq_dac=%u",
                 w_ok ? "OK" : "FAIL", w_check.en_out, w_check.microsteps, w_check.trq_dac_raw);
    drv1.logFaults(radMotor.getName());

    radMotor.setAccelerationStepsPerSec2(AppConfig::WINDER_ACCEL_SPS2);
    radMotor.setTargetSpeedRPM(AppConfig::WINDER_SPEED_RPM);

    radMotor.addPositionTriggerDeg(AppConfig::TRIGGER_DEG_1, onAngleTrigger, TriggerDir::FORWARD_ONLY);
    radMotor.addPositionTriggerDeg(AppConfig::TRIGGER_DEG_2, onAngleTrigger, TriggerDir::BOTH);
    radMotor.addIterationTrigger(AppConfig::TRIGGER_ITER_LIMIT, onIterationTrigger);

    // =========================================================================
    // 4. TRAVERSE (MP6602)
    // =========================================================================
    Logger::info("MAIN", "--- Inicializace TRAVERSE (MP6602) ---");
    traverse.begin();
    pwm2.attachStepCallback([]() { traverse.registerStep(); });

    // Výpis případných chyb před startem a jejich smazání
    mp1.logFaults(traverse.getName());
    mp1.clearFaults();

    MP6602Config m2_cfg = mp1.getConfig();
    m2_cfg.en_bit          = false;
    m2_cfg.unipolar_mode   = false; // Bipolární motor (4 vodiče)
    m2_cfg.open_load_dis   = false;
    m2_cfg.microsteps      = 16;
    m2_cfg.run_current_mA  = 1000;
    m2_cfg.hold_current_mA = 500;
    m2_cfg.auto_hold       = MP6602AutoHoldTime::DISABLED;
    m2_cfg.toff            = MP6602Toff::US_40;
    bool t_ok = mp1.applyConfig(m2_cfg);

    // Zpětné přečtení pro ověření komunikace
    MP6602Config t_check = mp1.getConfig();
    Logger::info(traverse.getName(), "Config %s | en=%d, microsteps=%u, run=%u mA, hold=%u mA",
                 t_ok ? "OK" : "FAIL",
                 t_check.en_bit, t_check.microsteps, t_check.run_current_mA, t_check.hold_current_mA);
    mp1.logFaults(traverse.getName());

    traverse.setAccelerationMMs2(50.0);
    traverse.setTargetSpeedMMs(20.0);

    // =========================================================================
    // 5. Senzory / koncáky (EXTI interrupt)
    // =========================================================================
    radMotor.attachSensorSwitch(
        HWConfig::END_BLDC_L,
        false,
        []() { radMotor.handleSensorInterrupt(); },
        5
    );
    Logger::info(radMotor.getName(), "Index senzor pin=%lu, aktualni stav=%s",
                 HWConfig::END_BLDC_L, radMotor.isSensorTriggered() ? "SEPNUTO" : "ROZEPNUTO");

    traverse.attachSensorSwitch(
        HWConfig::END_LIN,
        false,
        []() { traverse.handleSensorInterrupt(); },
        20
    );
    Logger::info(traverse.getName(), "Koncak pin=%lu, aktualni stav=%s",
                 HWConfig::END_LIN, traverse.isSensorTriggered() ? "SEPNUTO" : "ROZEPNUTO");

    // =========================================================================
    // 6. Startovní pohyb
    // =========================================================================
    if (!traverse.startHoming(false, onHomingDone)) {
        Logger::info("MAIN", "TRAVERSE homing preskocen (nema home pin).");
    }
    else {
        while (traverse.isHoming()) {
            traverse.update();
        }
    }

    radMotor.moveRevolutions(2.0);
    traverse.moveToMM(10.0);

    Logger::info("MAIN", "=== Setup dokoncen ===");
}

void loop() {
    // Neblokující aktualizace rampy, pozice a triggerů
    radMotor.update();
    traverse.update();

    // Ukázka periodického logování bez delay()
    uint32_t now = millis();
    if (now - last_status_ms >= AppConfig::STATUS_LOG_MS) {
        last_status_ms = now;

        // Log WINDER (DRV8434)
        Logger::info(radMotor.getName(), "pos=%.1f deg (%ld kroku), speed=%.1f sps, moving=%s, revs=%lu",
             radMotor.getPositionDeg(),
             static_cast<long>(radMotor.getPositionSteps()),
             radMotor.getSpeedStepsPerSec(),
             radMotor.isMoving() ? "ANO" : "NE",
             radMotor.getRevCount());

        // Log TRAVERSE (MP6602)
        Logger::info(traverse.getName(), "pos=%.2f mm (%ld kroku), speed=%.1f sps, moving=%s",
             traverse.getPositionMM(),
             static_cast<long>(traverse.getPositionSteps()),
             traverse.getSpeedStepsPerSec(),
             traverse.isMoving() ? "ANO" : "NE");

        // WINDER: jakmile dojede pohyb, otočí směr a udělá další otáčky
        if (!radMotor.isMoving()) {
            bool next_forward = !radMotor.isDirectionForward();
            radMotor.moveRevolutions(next_forward ? 1000.0 : -1000.0);
        }

        // TRAVERSE: jakmile dojede na pozici, pojede zpět mezi 0 mm a 10 mm
        if (!traverse.isMoving()) {
            double next_mm = (traverse.getPositionMM() > 5.0) ? 0.0 : 10.0;
            traverse.moveToMM(next_mm);
        }
    }
}