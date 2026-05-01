#include <stdio.h>
#include <string.h>
#include "obd2_can.h"
#include "mcp2518fd_can.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* ── Helpers ─────────────────────────────────────────────────────────────── */

static void send_flow_control(void) {
    uint8_t fc[8] = {0x30, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    mcp2518fd_send_msg(OBD_REQUEST_ID, 0, 0, 8, fc);
}

static bool is_obd_reply(unsigned long id) {
    return id >= OBD_REPLY_ID && id <= 0x7EFUL;
}

/* Drain stale frames before a new request. Capped at 32 to avoid an
 * infinite loop if check_receive never clears, then yields so the IDLE
 * task can reset the task watchdog (polling SPI blocks all tasks). */
static void flush_rx(void) {
    unsigned long id;
    uint8_t len, buf[8];
    for (int i = 0; i < 32 && mcp2518fd_check_receive() == CAN_MSGAVAIL; i++)
        mcp2518fd_read_msg(&id, &len, buf);
    vTaskDelay(pdMS_TO_TICKS(5));
}

static bool vin_is_valid(const uint8_t *vin) {
    for (int i = 0; i < 17; i++)
        if (vin[i] < 0x20 || vin[i] > 0x7E) return false;
    return true;
}

/* ── Service 01 — live PIDs ─────────────────────────────────────────────── */

void obd2_request_pid(uint8_t pid) {
    uint8_t buf[8] = {0x02, 0x01, pid, 0x00, 0x00, 0x00, 0x00, 0x00};
    mcp2518fd_send_msg(OBD_REQUEST_ID, 0, 0, 8, buf);
}

bool obd2_wait_for_pid(uint8_t pid, float *value, uint32_t timeout_ms) {
    uint32_t start = millis();
    while ((millis() - start) < timeout_ms) {
        if (mcp2518fd_check_receive() == CAN_MSGAVAIL) {
            unsigned long id;
            uint8_t len, buf[8];
            mcp2518fd_read_msg(&id, &len, buf);
            if (!is_obd_reply(id) || len < 4) continue;
            if (buf[1] != 0x41 || buf[2] != pid) continue;
            switch (pid) {
            case PID_RPM:          *value = ((buf[3] * 256.0f) + buf[4]) / 4.0f; break;
            case PID_SPEED:        *value = (float)buf[3];                        break;
            case PID_COOLANT_TEMP:
            case PID_INTAKE_TEMP:
            case PID_AMBIENT_TEMP:
            case PID_OIL_TEMP:     *value = (float)buf[3] - 40.0f;               break;
            case PID_ENGINE_LOAD:
            case PID_THROTTLE:
            case PID_FUEL_LEVEL:   *value = buf[3] * 100.0f / 255.0f;            break;
            default:               *value = (float)buf[3];                        break;
            }
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    return false;
}

bool obd2_query_pid(uint8_t pid, float *value, uint32_t timeout_ms) {
    flush_rx();
    obd2_request_pid(pid);
    return obd2_wait_for_pid(pid, value, timeout_ms);
}

/* ── Service 09 — VIN ───────────────────────────────────────────────────── */

bool obd2_read_vin(uint8_t pid, char *vin_out, uint32_t timeout_ms) {
    uint8_t req[8] = {0x02, 0x09, pid, 0x00, 0x00, 0x00, 0x00, 0x00};
    mcp2518fd_send_msg(OBD_REQUEST_ID, 0, 0, 8, req);

    uint8_t vin[17];
    int collected = 0;
    uint32_t start = millis();

    while ((millis() - start) < timeout_ms) {
        if (mcp2518fd_check_receive() != CAN_MSGAVAIL) {
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }
        unsigned long id;
        uint8_t len, buf[8];
        mcp2518fd_read_msg(&id, &len, buf);

        if (!is_obd_reply(id) || len < 2) continue;

        printf("VIN%d raw [ID=%03lX len=%d]:", pid == VIN_PID_STANDARD ? 1 : 2, id, len);
        for (int i = 0; i < len; i++) printf(" %02X", buf[i]);
        printf("\n");

        uint8_t frame_type = (buf[0] >> 4) & 0x0F;

        if (frame_type == 0x1) {
            /* First Frame: buf[2]=0x49, buf[3]=pid, buf[4]=item count, buf[5..7]=vin[0..2] */
            if (len < 8 || buf[2] != 0x49 || buf[3] != pid) continue;
            for (int i = 0; i < 3 && collected < 17; i++)
                vin[collected++] = buf[5 + i];
            send_flow_control();

        } else if (frame_type == 0x2) {
            /* Consecutive Frame: buf[0]=seq, buf[1..7]=data */
            for (int i = 1; i < (int)len && collected < 17; i++)
                vin[collected++] = buf[i];
            if (collected >= 17) {
                if (!vin_is_valid(vin)) return false;
                memcpy(vin_out, vin, 17);
                vin_out[17] = '\0';
                return true;
            }

        } else if (frame_type == 0x0) {
            /* Single Frame: some ECUs fit VIN in one frame */
            if (buf[1] == 0x49 && buf[2] == pid) {
                for (int i = 4; i < (int)len && collected < 17; i++)
                    vin[collected++] = buf[i];
                if (collected >= 17) {
                    if (!vin_is_valid(vin)) return false;
                    memcpy(vin_out, vin, 17);
                    vin_out[17] = '\0';
                    return true;
                }
            }
        }
    }
    return false;
}

/* ── Service 03 — stored DTCs ───────────────────────────────────────────── */

void obd2_read_dtc(uint32_t timeout_ms) {
    static const char * const prefix[16] = {
        "P0","P1","P2","P3","C0","C1","C2","C3",
        "B0","B1","B2","B3","U0","U1","U2","U3"
    };

    uint8_t req[8] = {0x01, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    mcp2518fd_send_msg(OBD_REQUEST_ID, 0, 0, 8, req);

    uint8_t payload[128];
    int payload_len = 0;
    int expected = 0;
    bool got_ff = false;
    uint32_t start = millis();

    while ((millis() - start) < timeout_ms) {
        if (mcp2518fd_check_receive() != CAN_MSGAVAIL) {
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }
        unsigned long id;
        uint8_t len, buf[8];
        mcp2518fd_read_msg(&id, &len, buf);

        if (!is_obd_reply(id) || len < 2) continue;

        printf("DTC raw [ID=%03lX len=%d]:", id, len);
        for (int i = 0; i < len; i++) printf(" %02X", buf[i]);
        printf("\n");

        uint8_t frame_type = (buf[0] >> 4) & 0x0F;

        if (frame_type == 0x0) {
            uint8_t sf_len = buf[0] & 0x0F;
            if (buf[1] != 0x43) continue;
            for (int i = 1; i < sf_len + 1 && i < len; i++)
                if (payload_len < (int)sizeof(payload))
                    payload[payload_len++] = buf[i];
            break;

        } else if (frame_type == 0x1) {
            expected = ((buf[0] & 0x0F) << 8) | buf[1];
            if (buf[2] != 0x43) continue;
            for (int i = 2; i < len; i++)
                if (payload_len < (int)sizeof(payload))
                    payload[payload_len++] = buf[i];
            send_flow_control();
            got_ff = true;

        } else if (frame_type == 0x2 && got_ff) {
            for (int i = 1; i < len; i++)
                if (payload_len < (int)sizeof(payload))
                    payload[payload_len++] = buf[i];
            if (payload_len >= expected) break;
        }
    }

    if (payload_len < 2 || payload[0] != 0x43) {
        printf("DTC: no response\n");
        return;
    }

    /* payload: [0x43, count, hi, lo, hi, lo, ...] */
    uint8_t count = payload[1];
    if (count == 0) {
        printf("DTC: none stored\n");
        return;
    }
    printf("DTC count: %d\n", count);
    for (int i = 0; i < count; i++) {
        int off = 2 + i * 2;
        if (off + 1 >= payload_len) break;
        uint8_t hi = payload[off];
        uint8_t lo = payload[off + 1];
        if (hi == 0x00 && lo == 0x00) continue;
        printf("DTC: %s%X%02X\n", prefix[(hi >> 4) & 0x0F], hi & 0x0F, lo);
    }
}
