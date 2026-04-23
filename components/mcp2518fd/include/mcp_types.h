#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_timer.h>
#include <rom/ets_sys.h>

typedef uint8_t  byte;
typedef uint16_t word;
typedef bool     boolean;

#ifndef HIGH
#define HIGH 1
#endif
#ifndef LOW
#define LOW  0
#endif

static inline void delay(uint32_t ms) {
    vTaskDelay(pdMS_TO_TICKS(ms ? ms : 1));
}

static inline void delayMicroseconds(uint32_t us) {
    ets_delay_us(us);
}

static inline uint32_t millis(void) {
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}
