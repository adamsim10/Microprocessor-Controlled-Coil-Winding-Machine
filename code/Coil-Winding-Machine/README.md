# Coil Winding Machine – STM32G491RE (Arduino Framework)

Firmware pro řízení navíječky cívek postavený na platformě **STM32G491RE** s Arduino frameworkem (PlatformIO). Projekt je navržen modulárně s oddělením hardwarové konfigurace, driverů, generování kroků a logiky jednotlivých os.

## Struktura projektu

- `include/` – Hlavičkové soubory (`.h`) s rozhraním, konfigurací pinů a třídami.
  - `HWConfig.h` – Centrální mapování pinů, SPI sběrnic, timerů a EXTI koncáků.
  - `Logger.h` – Statický logger s podporou úrovní (`ERROR` až `TRACE`) a časových razítek.
  - `IStepperDriver.h` – Abstraktní rozhraní pro drivery krokových motorů.
  - `DRV8434Driver.h` – Driver pro Texas Instruments **DRV8434S** (SPI, 8bitové příkazy).
  - `MP6602Driver.h` – Driver pro MPS **MP6602** (SPI, 16bitové rámce, podpora BEMF a hold proudu).
  - `Drivers.h` – Zastřešující hlavička (stačí vložit pro přístup ke všem driverům).
  - `HardwareTimerPWM.h` – Generátor přesného STEP signálu přes hardwarový timer STM32.
  - `StepperAxis.h` – Základní třída osy (neblokující pohyb, lineární rampa, triggery, EXTI senzory).
  - `LinearAxis.h` – Lineární osa (práce v `mm`, `mm/s`, homing na koncák).
  - `RadialAxis.h` – Rotační osa (práce ve `deg`, `rad`, `RPM`, obvodové rychlosti drátu, počítání otáček).
- `src/` – Implementační soubory (`.cpp`) a vstupní body aplikace:
  - `main.cpp` – Finální program stroje.
  - `test_stepper.cpp` – Testovací program pro krokové motory (Winder na DRV8434S + Traverse na MP6602).
  - `test_bldc.cpp` – Testovací program pro BLDC motor (DRV8313 / SimpleFOC).

## Přepínání vstupního bodu (PlatformIO)

Vždy se kompiluje **pouze jeden** ze souborů `main.cpp`, `test_stepper.cpp`, nebo `test_bldc.cpp`. Výběr se řídí v `platformio.ini`, například:
