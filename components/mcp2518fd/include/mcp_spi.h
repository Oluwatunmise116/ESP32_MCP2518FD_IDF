#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void    mcp_spi_init(int sck, int mosi, int miso, int cs, int freq_hz);
uint8_t mcp_spi_transfer(uint8_t data);
void    mcp_spi_cs_select(void);
void    mcp_spi_cs_deselect(void);
void    mcp_spi_begin_transaction(void);
void    mcp_spi_end_transaction(void);

#ifdef __cplusplus
}
#endif
