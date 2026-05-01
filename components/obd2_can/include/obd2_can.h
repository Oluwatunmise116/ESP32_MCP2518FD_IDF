#pragma once

#include <stdint.h>
#include <stdbool.h>

/* ── CAN IDs ───────────────────────────────────────────────────────────── */
#define OBD_REQUEST_ID   0x7DFUL
#define OBD_REPLY_ID     0x7E8UL

/* ── Service 01 PID definitions ────────────────────────────────────────── */
#define PID_ENGINE_LOAD     0x04
#define PID_COOLANT_TEMP    0x05
#define PID_RPM             0x0C
#define PID_SPEED           0x0D
#define PID_INTAKE_TEMP     0x0F
#define PID_THROTTLE        0x11
#define PID_RUNTIME         0x1F
#define PID_FUEL_LEVEL      0x2F
#define PID_AMBIENT_TEMP    0x46
#define PID_OIL_TEMP        0x5C

/* ── Service 09 VIN PID options ─────────────────────────────────────────── */
#define VIN_PID_STANDARD    0x02   /* most vehicles */
#define VIN_PID_ALTERNATE   0x04   /* some manufacturers */

/* ── Service 01 — live PIDs ─────────────────────────────────────────────── */

/* Send a service-01 PID request onto the bus. */
void obd2_request_pid(uint8_t pid);

/*
 * Wait for a service-01 response and decode it into *value.
 * Returns true on success, false on timeout.
 */
bool obd2_wait_for_pid(uint8_t pid, float *value, uint32_t timeout_ms);

/*
 * Preferred single-call alternative: flushes stale RX frames, sends the
 * request, then waits for the response. Avoids timeouts caused by late
 * responses from a previous request sitting in the buffer.
 */
bool obd2_query_pid(uint8_t pid, float *value, uint32_t timeout_ms);

/* ── Service 09 — vehicle information ──────────────────────────────────── */

/*
 * Request and receive the VIN (17 chars) via service 09.
 * pid: VIN_PID_STANDARD (0x02) or VIN_PID_ALTERNATE (0x04).
 * vin_out must be at least 18 bytes.
 * Handles ISO 15765-2 single-frame and multi-frame responses.
 * Returns true on success, false on timeout.
 */
bool obd2_read_vin(uint8_t pid, char *vin_out, uint32_t timeout_ms);

/* ── Service 03 — stored DTCs ───────────────────────────────────────────── */

/*
 * Request stored DTCs (service 03) and print each one formatted as
 * P0133, U1016, B0100, etc., per ISO 15031-6 / SAE J2012.
 * Handles multi-frame ISO 15765-2 responses.
 */
void obd2_read_dtc(uint32_t timeout_ms);
