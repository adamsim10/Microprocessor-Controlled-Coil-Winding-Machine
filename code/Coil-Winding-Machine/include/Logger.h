#pragma once
#include <Arduino.h>
#include <Print.h>
#include <cstdarg>

/**
 * @brief Úrovně závažnosti logovacích zpráv.
 */
enum class LogLevel : uint8_t {
    NONE  = 0, ///< Logování zcela vypnuto
    ERROR = 1, ///< Kritické chyby a selhání komunikace/HW
    WARN  = 2, ///< Varování (např. náraz na koncák, omezení proudu)
    INFO  = 3, ///< Běžné informační zprávy o stavu a přechodech
    DEBUG = 4, ///< Ladicí detaily (zápisy do registrů, změny směru)
    TRACE = 5  ///< Vysokofrekvenční výpisy (PWM, rampa, ISR diagnostika)
};

/**
 * @brief Statický logger formátovaných zpráv s časovým razítkem (millis).
 *
 * Výstupní formát: `[<millis>][<LEVEL>][<TAG>] <zpráva>`
 */
class Logger {
public:
    /**
     * @brief Inicializuje logger a nastaví výstupní stream (typicky Serial).
     * @param output Reference na objekt dědící z Print.
     * @param level Výchozí maximální úroveň logování.
     */
    static void begin(Print& output, LogLevel level = LogLevel::INFO);

    /// Nastaví novou úroveň filtrování zpráv.
    static void setLevel(LogLevel level);

    /// Vrátí aktuální úroveň filtrování zpráv.
    static LogLevel getLevel();

    /// Obecná metoda pro výpis zprávy se zadanou úrovní (printf syntaxe).
    static void log(LogLevel level, const char* tag, const char* format, ...);
    static void error(const char* tag, const char* format, ...);
    static void warn(const char* tag, const char* format, ...);
    static void info(const char* tag, const char* format, ...);
    static void debug(const char* tag, const char* format, ...);
    static void trace(const char* tag, const char* format, ...);

private:
    static Print* _output;
    static LogLevel _current_level;
    static const char* levelToString(LogLevel level);
    static void vlog(LogLevel level, const char* tag, const char* format, va_list args);
};