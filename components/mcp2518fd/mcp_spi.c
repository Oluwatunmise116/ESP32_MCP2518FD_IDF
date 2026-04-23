#include "mcp_spi.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_log.h"

static spi_device_handle_t s_spi;
static int s_cs_pin = -1;

void mcp_spi_init(int sck, int mosi, int miso, int cs, int freq_hz) {
    s_cs_pin = cs;

    gpio_reset_pin((gpio_num_t)cs);
    gpio_set_direction((gpio_num_t)cs, GPIO_MODE_OUTPUT);
    gpio_set_level((gpio_num_t)cs, 1);

    spi_bus_config_t buscfg = {
        .mosi_io_num   = mosi,
        .miso_io_num   = miso,
        .sclk_io_num   = sck,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 0,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO));

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = freq_hz,
        .mode           = 0,
        .spics_io_num   = -1,   /* manual CS */
        .queue_size     = 7,
    };
    ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &devcfg, &s_spi));
}

uint8_t mcp_spi_transfer(uint8_t data) {
    spi_transaction_t t = {
        .flags  = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA,
        .length = 8,
    };
    t.tx_data[0] = data;
    spi_device_polling_transmit(s_spi, &t);
    return t.rx_data[0];
}

void mcp_spi_cs_select(void)         { gpio_set_level((gpio_num_t)s_cs_pin, 0); }
void mcp_spi_cs_deselect(void)       { gpio_set_level((gpio_num_t)s_cs_pin, 1); }
void mcp_spi_begin_transaction(void) {}
void mcp_spi_end_transaction(void)   {}
