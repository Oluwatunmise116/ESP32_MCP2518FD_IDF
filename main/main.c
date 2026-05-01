#include <stdio.h>
#include "obd2_can.h"
#include "mcp_spi.h"
#include "mcp2518fd_can.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define CAN_CS_PIN   5
#define CAN_INT_PIN  4
#define CAN_SCK_PIN  18
#define CAN_MISO_PIN 19
#define CAN_MOSI_PIN 23

void app_main(void) {
    mcp_spi_init(CAN_SCK_PIN, CAN_MOSI_PIN, CAN_MISO_PIN, CAN_CS_PIN, 4000000);

    gpio_reset_pin((gpio_num_t)CAN_INT_PIN);
    gpio_set_direction((gpio_num_t)CAN_INT_PIN, GPIO_MODE_INPUT);
    gpio_set_pull_mode((gpio_num_t)CAN_INT_PIN, GPIO_PULLUP_ONLY);

    mcp2518fd_set_mode(CAN_NORMAL_MODE);

    while (mcp2518fd_begin(CAN_500K_1M, MCP2518FD_40MHz) != CAN_OK) {
        printf("MCP2518FD init failed, retrying...\n");
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    printf("MCP2518FD init OK\n");

    /* Accept only OBD-II reply IDs: 0x7E8–0x7EF (standard 11-bit).
     * Filter 0x7E8, mask 0x7F8 — the lower 3 bits are don't-care,
     * so all 8 possible ECU reply addresses pass while the rest of
     * the bus traffic is dropped in hardware before filling the FIFO. */
    mcp2518fd_init_mask(0, 0, 0x7F8);
    mcp2518fd_init_filt(0, 0, 0x7E8);

    /* ── Run-once startup reads ─────────────────────────────────────────── */
    char vin[18];
    if (obd2_read_vin(VIN_PID_STANDARD, vin, 2000))
        printf("VIN1 (09 02): %s\n", vin);
    else
        printf("VIN1 (09 02): timeout\n");

    if (obd2_read_vin(VIN_PID_ALTERNATE, vin, 2000))
        printf("VIN2 (09 04): %s\n", vin);
    else
        printf("VIN2 (09 04): timeout\n");

    obd2_read_dtc(2000);

    /* ── Polling loop ───────────────────────────────────────────────────── */
    float value;
    while (1) {
        if (obd2_query_pid(PID_RPM, &value, 500))
            printf("RPM: %.1f\n", value);
        else
            printf("RPM: timeout\n");

        if (obd2_query_pid(PID_SPEED, &value, 500))
            printf("Speed: %.0f km/h\n", value);
        else
            printf("Speed: timeout\n");

        if (obd2_query_pid(PID_COOLANT_TEMP, &value, 500))
            printf("Coolant Temp: %.0f C\n", value);
        else
            printf("Coolant Temp: timeout\n");

        if (obd2_query_pid(PID_FUEL_LEVEL, &value, 500))
            printf("Fuel Level: %.1f%%\n", value);
        else
            printf("Fuel Level: timeout\n");

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
