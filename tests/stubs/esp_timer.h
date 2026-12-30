#pragma once
#include "Arduino.h"

// Runs the sketch's periodic timer as the mocked clock moves, including while loop() is stuck in a
// Bluetooth call: BLE.poll() calls mock::runTimers().
constexpr int ESP_OK = 0;
using esp_timer_handle_t = int;
struct esp_timer_create_args_t {
    void (*callback)(void*);
    void* arg;
    const char* name;
    bool skip_unhandled_events;
};

namespace mock {
inline void (*timerCallback)(void*) = nullptr;
inline unsigned long timerPeriod = 0, timerDue = 0;
inline int restarts = 0;
inline bool timerStarts = true, timerSkips = false;
inline void runTimers() {
    while (timerPeriod && now >= timerDue) {
        const bool skip = timerSkips && (now - timerDue) / timerPeriod > 1; // as ESP-IDF does
        timerDue = (skip ? now : timerDue) + timerPeriod;
        timerCallback(nullptr);
    }
}
}

inline int esp_timer_create(const esp_timer_create_args_t* args, esp_timer_handle_t*) {
    mock::timerCallback = args->callback;
    mock::timerSkips = args->skip_unhandled_events;
    return ESP_OK;
}
inline int esp_timer_start_periodic(esp_timer_handle_t, uint64_t microseconds) {
    if (!mock::timerStarts) return -1;
    mock::timerPeriod = microseconds / 1000;
    mock::timerDue = mock::now + mock::timerPeriod;
    return ESP_OK;
}
inline void esp_restart() { ++mock::restarts; }
