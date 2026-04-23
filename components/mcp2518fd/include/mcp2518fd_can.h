#ifndef _MCP2518FD_CAN_H_
#define _MCP2518FD_CAN_H_

#include <stdint.h>
#include <stdbool.h>
#include "mcp2518fd_can_dfs.h"

/* Return codes */
#define CAN_OK              (0)
#define CAN_FAILINIT        (1)
#define CAN_FAILTX          (2)
#define CAN_MSGAVAIL        (3)
#define CAN_NOMSG           (4)
#define CAN_CTRLERROR       (5)
#define CAN_GETTXBFTIMEOUT  (6)
#define CAN_SENDMSGTIMEOUT  (7)
#define CAN_FAIL            (0xff)

/* Legacy speed enum (passed to mcp2518fd_begin as speedset) */
typedef enum {
    CAN_NOBPS,
    CAN_5KBPS,
    CAN_10KBPS,
    CAN_20KBPS,
    CAN_25KBPS,
    CAN_31K25BPS,
    CAN_33KBPS,
    CAN_40KBPS,
    CAN_50KBPS,
    CAN_80KBPS,
    CAN_83K3BPS,
    CAN_95KBPS,
    CAN_95K2BPS,
    CAN_100KBPS,
    CAN_125KBPS,
    CAN_200KBPS,
    CAN_250KBPS,
    CAN_500KBPS,
    CAN_666KBPS,
    CAN_800KBPS,
    CAN_1000KBPS,
} MCP_BITTIME_SETUP;

/* Build a CAN-FD bitrate word: factor=0 means classic CAN */
#define CANFD_BITRATE(arb, factor)  (((uint32_t)(factor) << 24) | ((uint32_t)(arb) & 0xFFFFFUL))

/* Public API */
uint8_t       mcp2518fd_begin(uint32_t speedset, uint8_t clockset);
void          mcp2518fd_set_mode(uint8_t opMode);
uint8_t       mcp2518fd_get_mode(void);
uint8_t       mcp2518fd_check_receive(void);
uint8_t       mcp2518fd_read_msg(unsigned long *id, uint8_t *len, uint8_t *buf);
uint8_t       mcp2518fd_send_msg(unsigned long id, uint8_t ext, uint8_t rtr,
                                  uint8_t len, const uint8_t *buf);
uint8_t       mcp2518fd_check_error(uint8_t *err_ptr);
unsigned long mcp2518fd_get_can_id(void);
uint8_t       mcp2518fd_is_remote_request(void);
uint8_t       mcp2518fd_is_extended_frame(void);
void          mcp2518fd_enable_tx_interrupt(bool enable);
uint8_t       mcp2518fd_init_mask(uint8_t num, uint8_t ext, unsigned long ulData);
uint8_t       mcp2518fd_init_filt(uint8_t num, uint8_t ext, unsigned long ulData);
void          mcp2518fd_set_sleep_wakeup(uint8_t enable);
uint8_t       mcp2518fd_sleep(void);
uint8_t       mcp2518fd_wake(void);

/* CANFD DLC helpers */
uint8_t canfd_dlc2len(uint8_t dlc);
uint8_t canfd_len2dlc(uint8_t len);

#endif /* _MCP2518FD_CAN_H_ */
