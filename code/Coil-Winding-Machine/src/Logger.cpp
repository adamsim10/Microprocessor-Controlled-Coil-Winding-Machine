/**
 * @file Logger.cpp
 * @brief Implementace statického loggeru s formátováním a časovým razítkem.
 */
#include "Logger.h"
#include <cstdarg>
#include <cstdio>

Print* Logger::_output = nullptr;
LogLevel Logger::_current_level = LogLevel::INFO;

void Logger::begin(Print& output, LogLevel level) {
    _output = &output;
    _current_level = level;

    if (_output != nullptr && _current_level != LogLevel::NONE) {
        _output->print('[');
        _output->print(millis());
        _output->print("][LOG] Logger spusten (level=");
        _output->print(levelToString(_current_level));
        _output->println(')');
    }
}

void Logger::setLevel(LogLevel level) {
    _current_level = level;
}

LogLevel Logger::getLevel() {
    return _current_level;
}

/// Převede enum LogLevel na třípísmennou zkratku pro výstup.
const char* Logger::levelToString(LogLevel level) {
    switch (level) {
        case LogLevel::ERROR: return "ERR";
        case LogLevel::WARN:  return "WRN";
        case LogLevel::INFO:  return "INF";
        case LogLevel::DEBUG: return "DBG";
        case LogLevel::TRACE: return "TRC";
        default:              return "---";
    }
}

/// Společná metoda pro naformátování a odeslání zprávy do výstupního streamu.
void Logger::vlog(LogLevel level, const char* tag, const char* format, va_list args) {
    if (_output == nullptr || level == LogLevel::NONE || level > _current_level) {
        return;
    }

    char buffer[128];
    vsnprintf(buffer, sizeof(buffer), format, args);

    _output->print('[');
    _output->print(millis());
    _output->print("][");
    _output->print(levelToString(level));
    _output->print("][");
    _output->print(tag);
    _output->print("] ");
    _output->println(buffer);
}

void Logger::log(LogLevel level, const char* tag, const char* format, ...) {
    va_list args;
    va_start(args, format);
    vlog(level, tag, format, args);
    va_end(args);
}

void Logger::error(const char* tag, const char* format, ...) {
    va_list args;
    va_start(args, format);
    vlog(LogLevel::ERROR, tag, format, args);
    va_end(args);
}

void Logger::warn(const char* tag, const char* format, ...) {
    va_list args;
    va_start(args, format);
    vlog(LogLevel::WARN, tag, format, args);
    va_end(args);
}

void Logger::info(const char* tag, const char* format, ...) {
    va_list args;
    va_start(args, format);
    vlog(LogLevel::INFO, tag, format, args);
    va_end(args);
}

void Logger::debug(const char* tag, const char* format, ...) {
    va_list args;
    va_start(args, format);
    vlog(LogLevel::DEBUG, tag, format, args);
    va_end(args);
}

void Logger::trace(const char* tag, const char* format, ...) {
    va_list args;
    va_start(args, format);
    vlog(LogLevel::TRACE, tag, format, args);
    va_end(args);
}