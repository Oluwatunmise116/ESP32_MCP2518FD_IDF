/* Derived from Microchip MCP2518FD SDK — converted to pure C for ESP-IDF */
#include "mcp2518fd_can.h"
#include "mcp_spi.h"
#include "mcp_types.h"
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <limits.h>

/* ── SPI macros ─────────────────────────────────────────────────────────── */
#define spi_readwrite(x)   mcp_spi_transfer(x)
#define SPI_BEGIN()        mcp_spi_begin_transaction()
#define SPI_END()          mcp_spi_end_transaction()
#define Nop()              __asm__ volatile("nop")

/* ── Driver constants ───────────────────────────────────────────────────── */
#define SPI_DEFAULT_BUFFER_LENGTH  96
#define MAX_TXQUEUE_ATTEMPTS       50
#define APP_TX_FIFO                CAN_FIFO_CH2
#define APP_RX_FIFO                CAN_FIFO_CH1

/* ── Lookup tables ──────────────────────────────────────────────────────── */
static const uint16_t crc16_table[256] = {
    0x0000, 0x8005, 0x800F, 0x000A, 0x801B, 0x001E, 0x0014, 0x8011, 0x8033,
    0x0036, 0x003C, 0x8039, 0x0028, 0x802D, 0x8027, 0x0022, 0x8063, 0x0066,
    0x006C, 0x8069, 0x0078, 0x807D, 0x8077, 0x0072, 0x0050, 0x8055, 0x805F,
    0x005A, 0x804B, 0x004E, 0x0044, 0x8041, 0x80C3, 0x00C6, 0x00CC, 0x80C9,
    0x00D8, 0x80DD, 0x80D7, 0x00D2, 0x00F0, 0x80F5, 0x80FF, 0x00FA, 0x80EB,
    0x00EE, 0x00E4, 0x80E1, 0x00A0, 0x80A5, 0x80AF, 0x00AA, 0x80BB, 0x00BE,
    0x00B4, 0x80B1, 0x8093, 0x0096, 0x009C, 0x8099, 0x0088, 0x808D, 0x8087,
    0x0082, 0x8183, 0x0186, 0x018C, 0x8189, 0x0198, 0x819D, 0x8197, 0x0192,
    0x01B0, 0x81B5, 0x81BF, 0x01BA, 0x81AB, 0x01AE, 0x01A4, 0x81A1, 0x01E0,
    0x81E5, 0x81EF, 0x01EA, 0x81FB, 0x01FE, 0x01F4, 0x81F1, 0x81D3, 0x01D6,
    0x01DC, 0x81D9, 0x01C8, 0x81CD, 0x81C7, 0x01C2, 0x0140, 0x8145, 0x814F,
    0x014A, 0x815B, 0x015E, 0x0154, 0x8151, 0x8173, 0x0176, 0x017C, 0x8179,
    0x0168, 0x816D, 0x8167, 0x0162, 0x8123, 0x0126, 0x012C, 0x8129, 0x0138,
    0x813D, 0x8137, 0x0132, 0x0110, 0x8115, 0x811F, 0x011A, 0x810B, 0x010E,
    0x0104, 0x8101, 0x8303, 0x0306, 0x030C, 0x8309, 0x0318, 0x831D, 0x8317,
    0x0312, 0x0330, 0x8335, 0x833F, 0x033A, 0x832B, 0x032E, 0x0324, 0x8321,
    0x0360, 0x8365, 0x836F, 0x036A, 0x837B, 0x037E, 0x0374, 0x8371, 0x8353,
    0x0356, 0x035C, 0x8359, 0x0348, 0x834D, 0x8347, 0x0342, 0x03C0, 0x83C5,
    0x83CF, 0x03CA, 0x83DB, 0x03DE, 0x03D4, 0x83D1, 0x83F3, 0x03F6, 0x03FC,
    0x83F9, 0x03E8, 0x83ED, 0x83E7, 0x03E2, 0x83A3, 0x03A6, 0x03AC, 0x83A9,
    0x03B8, 0x83BD, 0x83B7, 0x03B2, 0x0390, 0x8395, 0x839F, 0x039A, 0x838B,
    0x038E, 0x0384, 0x8381, 0x0280, 0x8285, 0x828F, 0x028A, 0x829B, 0x029E,
    0x0294, 0x8291, 0x82B3, 0x02B6, 0x02BC, 0x82B9, 0x02A8, 0x82AD, 0x82A7,
    0x02A2, 0x82E3, 0x02E6, 0x02EC, 0x82E9, 0x02F8, 0x82FD, 0x82F7, 0x02F2,
    0x02D0, 0x82D5, 0x82DF, 0x02DA, 0x82CB, 0x02CE, 0x02C4, 0x82C1, 0x8243,
    0x0246, 0x024C, 0x8249, 0x0258, 0x825D, 0x8257, 0x0252, 0x0270, 0x8275,
    0x827F, 0x027A, 0x826B, 0x026E, 0x0264, 0x8261, 0x0220, 0x8225, 0x822F,
    0x022A, 0x823B, 0x023E, 0x0234, 0x8231, 0x8213, 0x0216, 0x021C, 0x8219,
    0x0208, 0x820D, 0x8207, 0x0202
};

/* ── Instance state (single global instance) ───────────────────────────── */
static uint8_t            s_ext_flg = 0;
static unsigned long      s_can_id  = 0;
static uint8_t            s_rtr     = 0;
static CAN_OPERATION_MODE s_mcpMode = CAN_CLASSIC_MODE;
static uint32_t           s_mSysClock = 0;
static uint32_t           s_mDesiredArbitrationBitRate = 0;
static uint8_t            s_mDataBitRateFactor = 0;
static uint8_t            s_mDataPhaseSegment1 = 0;
static uint8_t            s_mDataPhaseSegment2 = 0;
static uint8_t            s_mDataSJW = 0;
static uint16_t           s_mBitRatePrescaler = 0;
static uint16_t           s_mArbitrationPhaseSegment1 = 0;
static uint8_t            s_mArbitrationPhaseSegment2 = 0;
static uint8_t            s_mArbitrationSJW = 0;
static bool               s_mArbitrationBitRateClosedToDesiredRate = false;
static int8_t             s_mTDCO = 0;

static CAN_CONFIG         s_config;
static CAN_RX_FIFO_CONFIG s_rxConfig;
static REG_CiFLTOBJ       s_fObj;
static REG_CiMASK         s_mObj;
static CAN_RX_FIFO_EVENT  s_rxFlags;
static CAN_RX_MSGOBJ      s_rxObj;
static uint8_t            s_rxd[MAX_DATA_BYTES];

static CAN_TX_FIFO_CONFIG s_txConfig;
static CAN_TX_FIFO_EVENT  s_txFlags;
static CAN_TX_MSGOBJ      s_txObj;
static uint8_t            s_txd[MAX_DATA_BYTES];

static uint8_t s_spiTxBuf[SPI_DEFAULT_BUFFER_LENGTH + 2];
static uint8_t s_spiRxBuf[SPI_DEFAULT_BUFFER_LENGTH];

/* ── Bit-time calc constants ─────────────────────────────────────────────── */
#define MAX_BRP                          256u
#define MAX_ARBITRATION_PHASE_SEGMENT_1  256u
#define MAX_ARBITRATION_PHASE_SEGMENT_2  128u
#define MAX_ARBITRATION_SJW              128u
#define MAX_DATA_PHASE_SEGMENT_1         32u
#define MAX_DATA_PHASE_SEGMENT_2         16u
#define MAX_DATA_SJW                     16u
#define CRCBASE                          0xFFFF
#define CRCUPPER                         1

/* ── Forward declarations (internal) ───────────────────────────────────── */
static int8_t  mcp2518fd_reset(void);
static int8_t  mcp2518fd_ReadByte(uint16_t address, uint8_t *rxd);
static int8_t  mcp2518fd_WriteByte(uint16_t address, uint8_t txd);
static int8_t  mcp2518fd_ReadWord(uint16_t address, uint32_t *rxd);
static int8_t  mcp2518fd_WriteWord(uint16_t address, uint32_t txd);
static int8_t  mcp2518fd_ReadHalfWord(uint16_t address, uint16_t *rxd);
static int8_t  mcp2518fd_WriteHalfWord(uint16_t address, uint16_t txd);
static int8_t  mcp2518fd_ReadByteArray(uint16_t address, uint8_t *rxd, uint16_t nBytes);
static int8_t  mcp2518fd_WriteByteArray(uint16_t address, uint8_t *txd, uint16_t nBytes);
static int8_t  mcp2518fd_WriteByteSafe(uint16_t address, uint8_t txd);
static int8_t  mcp2518fd_WriteWordSafe(uint16_t address, uint32_t txd);
static int8_t  mcp2518fd_ReadByteArrayWithCRC(uint16_t address, uint8_t *rxd, uint16_t nBytes, bool fromRam, bool *crcIsCorrect);
static int8_t  mcp2518fd_WriteByteArrayWithCRC(uint16_t address, uint8_t *txd, uint16_t nBytes, bool fromRam);
static int8_t  mcp2518fd_ReadWordArray(uint16_t address, uint32_t *rxd, uint16_t nWords);
static int8_t  mcp2518fd_WriteWordArray(uint16_t address, uint32_t *txd, uint16_t nWords);
static int8_t  mcp2518fd_EccEnable(void);
static int8_t  mcp2518fd_RamInit(uint8_t d);
static int8_t  mcp2518fd_ConfigureObjectReset(CAN_CONFIG *config);
static int8_t  mcp2518fd_Configure(CAN_CONFIG *config);
static int8_t  mcp2518fd_TransmitChannelConfigureObjectReset(CAN_TX_FIFO_CONFIG *config);
static int8_t  mcp2518fd_TransmitChannelConfigure(CAN_FIFO_CHANNEL channel, CAN_TX_FIFO_CONFIG *config);
static int8_t  mcp2518fd_ReceiveChannelConfigureObjectReset(CAN_RX_FIFO_CONFIG *config);
static int8_t  mcp2518fd_ReceiveChannelConfigure(CAN_FIFO_CHANNEL channel, CAN_RX_FIFO_CONFIG *config);
static int8_t  mcp2518fd_FilterObjectConfigure(CAN_FILTER filter, CAN_FILTEROBJ_ID *id);
static int8_t  mcp2518fd_FilterMaskConfigure(CAN_FILTER filter, CAN_MASKOBJ_ID *mask);
static int8_t  mcp2518fd_FilterToFifoLink(CAN_FILTER filter, CAN_FIFO_CHANNEL channel, bool enable);
static int8_t  mcp2518fd_BitTimeConfigure(uint32_t speedset, CAN_SSP_MODE sspMode, CAN_SYSCLK_SPEED clk);
static int8_t  mcp2518fd_GpioModeConfigure(GPIO_PIN_MODE gpio0, GPIO_PIN_MODE gpio1);
static int8_t  mcp2518fd_TransmitChannelEventEnable(CAN_FIFO_CHANNEL channel, CAN_TX_FIFO_EVENT flags);
static int8_t  mcp2518fd_ReceiveChannelEventEnable(CAN_FIFO_CHANNEL channel, CAN_RX_FIFO_EVENT flags);
static int8_t  mcp2518fd_ModuleEventEnable(CAN_MODULE_EVENT flags);
static int8_t  mcp2518fd_OperationModeSelect(CAN_OPERATION_MODE opMode);
static CAN_OPERATION_MODE mcp2518fd_OperationModeGet(void);
static void    mcp2518fd_TransmitMessageQueue(void);
static int8_t  mcp2518fd_TransmitChannelEventGet(CAN_FIFO_CHANNEL channel, CAN_TX_FIFO_EVENT *flags);
static int8_t  mcp2518fd_ErrorCountStateGet(uint8_t *tec, uint8_t *rec, CAN_ERROR_STATE *flags);
static int8_t  mcp2518fd_TransmitChannelLoad(CAN_FIFO_CHANNEL channel, CAN_TX_MSGOBJ *txObj, uint8_t *data, uint32_t txdNumBytes, bool flush);
static int8_t  mcp2518fd_ReceiveChannelEventGet(CAN_FIFO_CHANNEL channel, CAN_RX_FIFO_EVENT *flags);
static int8_t  mcp2518fd_ReceiveMessageGet(CAN_FIFO_CHANNEL channel, CAN_RX_MSGOBJ *rxObj, uint8_t *rxd_out, uint8_t nBytes);
static int8_t  mcp2518fd_ReceiveChannelUpdate(CAN_FIFO_CHANNEL channel);
static int8_t  mcp2518fd_TransmitChannelUpdate(CAN_FIFO_CHANNEL channel, bool flush);
static int8_t  mcp2518fd_ReceiveChannelStatusGet(CAN_FIFO_CHANNEL channel, CAN_RX_FIFO_STATUS *status);
static int8_t  mcp2518fd_ErrorStateGet(CAN_ERROR_STATE *flags);
static int8_t  mcp2518fd_ModuleEventRxCodeGet(CAN_RXCODE *rxCode);
static int8_t  mcp2518fd_ModuleEventTxCodeGet(CAN_TXCODE *txCode);
static int8_t  mcp2518fd_TransmitChannelEventAttemptClear(CAN_FIFO_CHANNEL channel);
static int8_t  mcp2518fd_LowPowerModeEnable(void);
static int8_t  mcp2518fd_LowPowerModeDisable(void);
static int8_t  mcp2518fd_BitTimeConfigureNominal(void);
static int8_t  mcp2518fd_BitTimeConfigureData(CAN_SSP_MODE sspMode);
static int     calcBittime(uint32_t inDesiredArbitrationBitRate, uint32_t inTolerancePPM);
static uint32_t bittime_compat_to_mcp2518fd(uint32_t speedset);
static uint8_t  mcp2518fd_drv_init(uint32_t speedset, uint8_t clock);
static uint8_t  priv_readMsgBufID(volatile uint8_t *len, volatile uint8_t *buf);
static uint8_t  priv_sendMsg(const uint8_t *buf, uint8_t len, unsigned long id, uint8_t ext, uint8_t rtr, bool wait_sent);
static uint32_t DRV_CANFDSPI_DlcToDataBytes(CAN_DLC dlc);
static uint16_t DRV_CANFDSPI_CalculateCRC16(uint8_t *data, uint16_t size);

/* ═══════════════════════════════════════════════════════════════════════════
   SPI register access
   ═══════════════════════════════════════════════════════════════════════════ */

static uint16_t DRV_CANFDSPI_CalculateCRC16(uint8_t *data, uint16_t size) {
    uint16_t init = CRCBASE;
    while (size-- != 0) {
        uint8_t index = ((uint8_t *)&init)[CRCUPPER] ^ *data++;
        init = (init << 8) ^ crc16_table[index];
    }
    return init;
}

static int8_t mcp2518fd_reset(void) {
    s_spiTxBuf[0] = (uint8_t)(cINSTRUCTION_RESET << 4);
    s_spiTxBuf[1] = 0;
    SPI_BEGIN();
    MCP2518fd_SELECT();
    spi_readwrite(s_spiTxBuf[0]);
    spi_readwrite(s_spiTxBuf[1]);
    MCP2518fd_UNSELECT();
    SPI_END();
    delay(10);
    return 0;
}

static int8_t mcp2518fd_ReadByte(uint16_t address, uint8_t *rxd) {
    s_spiTxBuf[0] = (uint8_t)((cINSTRUCTION_READ << 4) + ((address >> 8) & 0xF));
    s_spiTxBuf[1] = (uint8_t)(address & 0xFF);
    SPI_BEGIN();
    MCP2518fd_SELECT();
    spi_readwrite(s_spiTxBuf[0]);
    spi_readwrite(s_spiTxBuf[1]);
    s_spiRxBuf[2] = spi_readwrite(0x00);
    MCP2518fd_UNSELECT();
    SPI_END();
    *rxd = s_spiRxBuf[2];
    return 0;
}

static int8_t mcp2518fd_WriteByte(uint16_t address, uint8_t txd) {
    s_spiTxBuf[0] = (uint8_t)((cINSTRUCTION_WRITE << 4) + ((address >> 8) & 0xF));
    s_spiTxBuf[1] = (uint8_t)(address & 0xFF);
    s_spiTxBuf[2] = txd;
    SPI_BEGIN();
    MCP2518fd_SELECT();
    spi_readwrite(s_spiTxBuf[0]);
    spi_readwrite(s_spiTxBuf[1]);
    spi_readwrite(s_spiTxBuf[2]);
    MCP2518fd_UNSELECT();
    SPI_END();
    return 0;
}

static int8_t mcp2518fd_ReadWord(uint16_t address, uint32_t *rxd) {
    uint8_t i;
    s_spiTxBuf[0] = (uint8_t)((cINSTRUCTION_READ << 4) + ((address >> 8) & 0xF));
    s_spiTxBuf[1] = (uint8_t)(address & 0xFF);
    SPI_BEGIN();
    MCP2518fd_SELECT();
    spi_readwrite(s_spiTxBuf[0]);
    spi_readwrite(s_spiTxBuf[1]);
    for (i = 2; i < 6; i++) { s_spiRxBuf[i] = spi_readwrite(0x00); }
    MCP2518fd_UNSELECT();
    SPI_END();
    *rxd = 0;
    for (i = 2; i < 6; i++) { *rxd += (uint32_t)s_spiRxBuf[i] << ((i - 2) * 8); }
    return 0;
}

static int8_t mcp2518fd_WriteWord(uint16_t address, uint32_t txd) {
    uint8_t i;
    s_spiTxBuf[0] = (uint8_t)((cINSTRUCTION_WRITE << 4) + ((address >> 8) & 0xF));
    s_spiTxBuf[1] = (uint8_t)(address & 0xFF);
    for (i = 0; i < 4; i++) { s_spiTxBuf[i + 2] = (uint8_t)((txd >> (i * 8)) & 0xFF); }
    SPI_BEGIN();
    MCP2518fd_SELECT();
    for (i = 0; i < 6; i++) { spi_readwrite(s_spiTxBuf[i]); }
    MCP2518fd_UNSELECT();
    SPI_END();
    return 0;
}

static int8_t mcp2518fd_ReadHalfWord(uint16_t address, uint16_t *rxd) {
    uint8_t i;
    s_spiTxBuf[0] = (uint8_t)((cINSTRUCTION_READ << 4) + ((address >> 8) & 0xF));
    s_spiTxBuf[1] = (uint8_t)(address & 0xFF);
    SPI_BEGIN();
    MCP2518fd_SELECT();
    spi_readwrite(s_spiTxBuf[0]);
    spi_readwrite(s_spiTxBuf[1]);
    for (i = 2; i < 4; i++) { s_spiRxBuf[i] = spi_readwrite(0x00); }
    MCP2518fd_UNSELECT();
    SPI_END();
    *rxd = 0;
    for (i = 2; i < 4; i++) { *rxd += (uint16_t)((uint32_t)s_spiRxBuf[i] << ((i - 2) * 8)); }
    return 0;
}

static int8_t mcp2518fd_WriteHalfWord(uint16_t address, uint16_t txd) {
    uint8_t i;
    s_spiTxBuf[0] = (uint8_t)((cINSTRUCTION_WRITE << 4) + ((address >> 8) & 0xF));
    s_spiTxBuf[1] = (uint8_t)(address & 0xFF);
    for (i = 0; i < 2; i++) { s_spiTxBuf[i + 2] = (uint8_t)((txd >> (i * 8)) & 0xFF); }
    SPI_BEGIN();
    MCP2518fd_SELECT();
    for (i = 0; i < 4; i++) { spi_readwrite(s_spiTxBuf[i]); }
    MCP2518fd_UNSELECT();
    SPI_END();
    return 0;
}

static int8_t mcp2518fd_ReadByteArray(uint16_t address, uint8_t *rxd, uint16_t nBytes) {
    uint16_t i;
    s_spiTxBuf[0] = (uint8_t)((cINSTRUCTION_READ << 4) + ((address >> 8) & 0xF));
    s_spiTxBuf[1] = (uint8_t)(address & 0xFF);
    SPI_BEGIN();
    MCP2518fd_SELECT();
    spi_readwrite(s_spiTxBuf[0]);
    spi_readwrite(s_spiTxBuf[1]);
    for (i = 0; i < nBytes; i++) { s_spiRxBuf[i + 2] = spi_readwrite(0x00); }
    MCP2518fd_UNSELECT();
    SPI_END();
    for (i = 0; i < nBytes; i++) { rxd[i] = s_spiRxBuf[i + 2]; }
    return 0;
}

static int8_t mcp2518fd_WriteByteArray(uint16_t address, uint8_t *txd, uint16_t nBytes) {
    uint16_t i;
    uint16_t spiTransferSize = nBytes + 2;
    s_spiTxBuf[0] = (uint8_t)((cINSTRUCTION_WRITE << 4) + ((address >> 8) & 0xF));
    s_spiTxBuf[1] = (uint8_t)(address & 0xFF);
    for (i = 2; i < spiTransferSize; i++) { s_spiTxBuf[i] = txd[i - 2]; }
    SPI_BEGIN();
    MCP2518fd_SELECT();
    spi_readwrite(s_spiTxBuf[0]);
    spi_readwrite(s_spiTxBuf[1]);
    for (i = 2; i < spiTransferSize; i++) { spi_readwrite(s_spiTxBuf[i]); }
    MCP2518fd_UNSELECT();
    SPI_END();
    return 0;
}

static int8_t mcp2518fd_WriteByteSafe(uint16_t address, uint8_t txd) {
    uint16_t crcResult;
    s_spiTxBuf[0] = (uint8_t)((cINSTRUCTION_WRITE_SAFE << 4) + ((address >> 8) & 0xF));
    s_spiTxBuf[1] = (uint8_t)(address & 0xFF);
    s_spiTxBuf[2] = txd;
    crcResult = DRV_CANFDSPI_CalculateCRC16(s_spiTxBuf, 3);
    s_spiTxBuf[3] = (crcResult >> 8) & 0xFF;
    s_spiTxBuf[4] = crcResult & 0xFF;
    SPI_BEGIN();
    MCP2518fd_SELECT();
    for (uint8_t i = 0; i < 5; i++) { spi_readwrite(s_spiTxBuf[i]); }
    MCP2518fd_UNSELECT();
    SPI_END();
    return 0;
}

static int8_t mcp2518fd_WriteWordSafe(uint16_t address, uint32_t txd) {
    uint8_t i;
    uint16_t crcResult;
    s_spiTxBuf[0] = (uint8_t)((cINSTRUCTION_WRITE_SAFE << 4) + ((address >> 8) & 0xF));
    s_spiTxBuf[1] = (uint8_t)(address & 0xFF);
    for (i = 0; i < 4; i++) { s_spiTxBuf[i + 2] = (uint8_t)((txd >> (i * 8)) & 0xFF); }
    crcResult = DRV_CANFDSPI_CalculateCRC16(s_spiTxBuf, 6);
    s_spiTxBuf[6] = (crcResult >> 8) & 0xFF;
    s_spiTxBuf[7] = crcResult & 0xFF;
    SPI_BEGIN();
    MCP2518fd_SELECT();
    for (i = 0; i < 8; i++) { spi_readwrite(s_spiTxBuf[i]); }
    MCP2518fd_UNSELECT();
    SPI_END();
    return 0;
}

static int8_t mcp2518fd_ReadByteArrayWithCRC(uint16_t address, uint8_t *rxd,
                                              uint16_t nBytes, bool fromRam,
                                              bool *crcIsCorrect) {
    uint8_t i;
    uint16_t spiTransferSize = nBytes + 5;
    s_spiTxBuf[0] = (uint8_t)((cINSTRUCTION_READ_CRC << 4) + ((address >> 8) & 0xF));
    s_spiTxBuf[1] = (uint8_t)(address & 0xFF);
    s_spiTxBuf[2] = fromRam ? (uint8_t)(nBytes >> 2) : (uint8_t)nBytes;
    SPI_BEGIN();
    MCP2518fd_SELECT();
    spi_readwrite(s_spiTxBuf[0]);
    spi_readwrite(s_spiTxBuf[1]);
    spi_readwrite(s_spiTxBuf[2]);
    for (i = 3; i < spiTransferSize; i++) { s_spiRxBuf[i] = spi_readwrite(0x00); }
    MCP2518fd_UNSELECT();
    SPI_END();
    uint16_t crcFromSpiSlave = (uint16_t)(s_spiRxBuf[spiTransferSize - 2] << 8) +
                               (uint16_t)(s_spiRxBuf[spiTransferSize - 1]);
    s_spiRxBuf[0] = s_spiTxBuf[0];
    s_spiRxBuf[1] = s_spiTxBuf[1];
    s_spiRxBuf[2] = s_spiTxBuf[2];
    uint16_t crcAtController = DRV_CANFDSPI_CalculateCRC16(s_spiRxBuf, nBytes + 3);
    *crcIsCorrect = (crcFromSpiSlave == crcAtController);
    for (i = 0; i < nBytes; i++) { rxd[i] = s_spiRxBuf[i + 3]; }
    return 0;
}

static int8_t mcp2518fd_WriteByteArrayWithCRC(uint16_t address, uint8_t *txd,
                                               uint16_t nBytes, bool fromRam) {
    uint16_t i;
    uint16_t spiTransferSize = nBytes + 5;
    s_spiTxBuf[0] = (uint8_t)((cINSTRUCTION_WRITE_CRC << 4) + ((address >> 8) & 0xF));
    s_spiTxBuf[1] = (uint8_t)(address & 0xFF);
    s_spiTxBuf[2] = fromRam ? (uint8_t)(nBytes >> 2) : (uint8_t)nBytes;
    for (i = 0; i < nBytes; i++) { s_spiTxBuf[i + 3] = txd[i]; }
    uint16_t crcResult = DRV_CANFDSPI_CalculateCRC16(s_spiTxBuf, spiTransferSize - 2);
    s_spiTxBuf[spiTransferSize - 2] = (uint8_t)((crcResult >> 8) & 0xFF);
    s_spiTxBuf[spiTransferSize - 1] = (uint8_t)(crcResult & 0xFF);
    SPI_BEGIN();
    MCP2518fd_SELECT();
    spi_readwrite(s_spiTxBuf[0]);
    spi_readwrite(s_spiTxBuf[1]);
    spi_readwrite(s_spiTxBuf[2]);
    for (i = 0; i < nBytes; i++) { spi_readwrite(s_spiTxBuf[i + 3]); }
    spi_readwrite(s_spiTxBuf[spiTransferSize - 2]);
    spi_readwrite(s_spiTxBuf[spiTransferSize - 1]);
    MCP2518fd_UNSELECT();
    SPI_END();
    return 0;
}

static int8_t mcp2518fd_ReadWordArray(uint16_t address, uint32_t *rxd, uint16_t nWords) {
    uint16_t i, j, n;
    REG_t w;
    uint16_t spiTransferSize = nWords * 4 + 2;
    s_spiTxBuf[0] = (cINSTRUCTION_READ << 4) + ((address >> 8) & 0xF);
    s_spiTxBuf[1] = address & 0xFF;
    SPI_BEGIN();
    MCP2518fd_SELECT();
    spi_readwrite(s_spiTxBuf[0]);
    spi_readwrite(s_spiTxBuf[1]);
    for (i = 2; i < spiTransferSize; i++) { s_spiRxBuf[i] = spi_readwrite(0x00); }
    MCP2518fd_UNSELECT();
    SPI_END();
    n = 2;
    for (i = 0; i < nWords; i++) {
        w.word = 0;
        for (j = 0; j < 4; j++, n++) { w.byte[j] = s_spiRxBuf[n]; }
        rxd[i] = w.word;
    }
    return 0;
}

static int8_t mcp2518fd_WriteWordArray(uint16_t address, uint32_t *txd, uint16_t nWords) {
    uint16_t i, j, n;
    REG_t w;
    uint16_t spiTransferSize = nWords * 4 + 2;
    s_spiTxBuf[0] = (cINSTRUCTION_WRITE << 4) + ((address >> 8) & 0xF);
    s_spiTxBuf[1] = address & 0xFF;
    n = 2;
    for (i = 0; i < nWords; i++) {
        w.word = txd[i];
        for (j = 0; j < 4; j++, n++) { s_spiTxBuf[n] = w.byte[j]; }
    }
    SPI_BEGIN();
    MCP2518fd_SELECT();
    spi_readwrite(s_spiTxBuf[0]);
    spi_readwrite(s_spiTxBuf[1]);
    for (i = 2; i < spiTransferSize; i++) { spi_readwrite(s_spiTxBuf[i]); }
    MCP2518fd_UNSELECT();
    SPI_END();
    return 0;
}

/* ═══════════════════════════════════════════════════════════════════════════
   Configuration helpers
   ═══════════════════════════════════════════════════════════════════════════ */

static int8_t mcp2518fd_EccEnable(void) {
    uint8_t d = 0;
    if (mcp2518fd_ReadByte(cREGADDR_ECCCON, &d)) return -1;
    d |= 0x01;
    if (mcp2518fd_WriteByte(cREGADDR_ECCCON, d)) return -2;
    return 0;
}

static int8_t mcp2518fd_RamInit(uint8_t d) {
    uint8_t txd[SPI_DEFAULT_BUFFER_LENGTH];
    uint32_t k;
    for (k = 0; k < SPI_DEFAULT_BUFFER_LENGTH; k++) { txd[k] = d; }
    uint16_t a = cRAMADDR_START;
    for (k = 0; k < (cRAM_SIZE / SPI_DEFAULT_BUFFER_LENGTH); k++) {
        if (mcp2518fd_WriteByteArray(a, txd, SPI_DEFAULT_BUFFER_LENGTH)) return -1;
        a += SPI_DEFAULT_BUFFER_LENGTH;
    }
    return 0;
}

static int8_t mcp2518fd_ConfigureObjectReset(CAN_CONFIG *config) {
    REG_CiCON ciCon;
    ciCon.word = canControlResetValues[cREGADDR_CiCON / 4];
    config->DNetFilterCount              = ciCon.bF.DNetFilterCount;
    config->IsoCrcEnable                 = ciCon.bF.IsoCrcEnable;
    config->ProtocolExpectionEventDisable = ciCon.bF.ProtocolExceptionEventDisable;
    config->WakeUpFilterEnable           = ciCon.bF.WakeUpFilterEnable;
    config->WakeUpFilterTime             = ciCon.bF.WakeUpFilterTime;
    config->BitRateSwitchDisable         = ciCon.bF.BitRateSwitchDisable;
    config->RestrictReTxAttempts         = ciCon.bF.RestrictReTxAttempts;
    config->EsiInGatewayMode             = ciCon.bF.EsiInGatewayMode;
    config->SystemErrorToListenOnly      = ciCon.bF.SystemErrorToListenOnly;
    config->StoreInTEF                   = ciCon.bF.StoreInTEF;
    config->TXQEnable                    = ciCon.bF.TXQEnable;
    config->TxBandWidthSharing           = ciCon.bF.TxBandWidthSharing;
    return 0;
}

static int8_t mcp2518fd_Configure(CAN_CONFIG *config) {
    REG_CiCON ciCon;
    ciCon.word = canControlResetValues[cREGADDR_CiCON / 4];
    ciCon.bF.DNetFilterCount              = config->DNetFilterCount;
    ciCon.bF.IsoCrcEnable                 = config->IsoCrcEnable;
    ciCon.bF.ProtocolExceptionEventDisable = config->ProtocolExpectionEventDisable;
    ciCon.bF.WakeUpFilterEnable           = config->WakeUpFilterEnable;
    ciCon.bF.WakeUpFilterTime             = config->WakeUpFilterTime;
    ciCon.bF.BitRateSwitchDisable         = config->BitRateSwitchDisable;
    ciCon.bF.RestrictReTxAttempts         = config->RestrictReTxAttempts;
    ciCon.bF.EsiInGatewayMode             = config->EsiInGatewayMode;
    ciCon.bF.SystemErrorToListenOnly      = config->SystemErrorToListenOnly;
    ciCon.bF.StoreInTEF                   = config->StoreInTEF;
    ciCon.bF.TXQEnable                    = config->TXQEnable;
    ciCon.bF.TxBandWidthSharing           = config->TxBandWidthSharing;
    if (mcp2518fd_WriteWord(cREGADDR_CiCON, ciCon.word)) return -1;
    return 0;
}

static int8_t mcp2518fd_TransmitChannelConfigureObjectReset(CAN_TX_FIFO_CONFIG *config) {
    REG_CiFIFOCON ciFifoCon;
    ciFifoCon.word = canFifoResetValues[0];
    config->RTREnable   = ciFifoCon.txBF.RTREnable;
    config->TxPriority  = ciFifoCon.txBF.TxPriority;
    config->TxAttempts  = ciFifoCon.txBF.TxAttempts;
    config->FifoSize    = ciFifoCon.txBF.FifoSize;
    config->PayLoadSize = ciFifoCon.txBF.PayLoadSize;
    return 0;
}

static int8_t mcp2518fd_TransmitChannelConfigure(CAN_FIFO_CHANNEL channel,
                                                   CAN_TX_FIFO_CONFIG *config) {
    REG_CiFIFOCON ciFifoCon;
    ciFifoCon.word = canFifoResetValues[0];
    ciFifoCon.txBF.TxEnable    = 1;
    ciFifoCon.txBF.FifoSize    = config->FifoSize;
    ciFifoCon.txBF.PayLoadSize = config->PayLoadSize;
    ciFifoCon.txBF.TxAttempts  = config->TxAttempts;
    ciFifoCon.txBF.TxPriority  = config->TxPriority;
    ciFifoCon.txBF.RTREnable   = config->RTREnable;
    uint16_t a = cREGADDR_CiFIFOCON + (channel * CiFIFO_OFFSET);
    return mcp2518fd_WriteWord(a, ciFifoCon.word);
}

static int8_t mcp2518fd_ReceiveChannelConfigureObjectReset(CAN_RX_FIFO_CONFIG *config) {
    REG_CiFIFOCON ciFifoCon;
    ciFifoCon.word = canFifoResetValues[0];
    config->FifoSize          = ciFifoCon.rxBF.FifoSize;
    config->PayLoadSize       = ciFifoCon.rxBF.PayLoadSize;
    config->RxTimeStampEnable = ciFifoCon.rxBF.RxTimeStampEnable;
    return 0;
}

static int8_t mcp2518fd_ReceiveChannelConfigure(CAN_FIFO_CHANNEL channel,
                                                  CAN_RX_FIFO_CONFIG *config) {
    if (channel == CAN_TXQUEUE_CH0) return -100;
    REG_CiFIFOCON ciFifoCon;
    ciFifoCon.word = canFifoResetValues[0];
    ciFifoCon.rxBF.TxEnable          = 0;
    ciFifoCon.rxBF.FifoSize          = config->FifoSize;
    ciFifoCon.rxBF.PayLoadSize       = config->PayLoadSize;
    ciFifoCon.rxBF.RxTimeStampEnable = config->RxTimeStampEnable;
    uint16_t a = cREGADDR_CiFIFOCON + (channel * CiFIFO_OFFSET);
    return mcp2518fd_WriteWord(a, ciFifoCon.word);
}

static int8_t mcp2518fd_FilterObjectConfigure(CAN_FILTER filter, CAN_FILTEROBJ_ID *id) {
    REG_CiFLTOBJ fObj;
    fObj.word = 0;
    fObj.bF   = *id;
    uint16_t a = cREGADDR_CiFLTOBJ + (filter * CiFILTER_OFFSET);
    return mcp2518fd_WriteWord(a, fObj.word);
}

static int8_t mcp2518fd_FilterMaskConfigure(CAN_FILTER filter, CAN_MASKOBJ_ID *mask) {
    REG_CiMASK mObj;
    mObj.word = 0;
    mObj.bF   = *mask;
    uint16_t a = cREGADDR_CiMASK + (filter * CiFILTER_OFFSET);
    return mcp2518fd_WriteWord(a, mObj.word);
}

static int8_t mcp2518fd_FilterToFifoLink(CAN_FILTER filter, CAN_FIFO_CHANNEL channel,
                                           bool enable) {
    REG_CiFLTCON_BYTE fCtrl;
    fCtrl.bF.Enable        = enable ? 1u : 0u;
    fCtrl.bF.BufferPointer = channel;
    uint16_t a = cREGADDR_CiFLTCON + filter;
    return mcp2518fd_WriteByte(a, fCtrl.byte);
}

/* ═══════════════════════════════════════════════════════════════════════════
   Bit-time calculation
   ═══════════════════════════════════════════════════════════════════════════ */

static int calcBittime(uint32_t inDesiredArbitrationBitRate, uint32_t inTolerancePPM) {
    if (s_mDataBitRateFactor <= 1) {
        const uint32_t maxTQCount = MAX_ARBITRATION_PHASE_SEGMENT_1 +
                                    MAX_ARBITRATION_PHASE_SEGMENT_2 + 1;
        uint32_t BRP = MAX_BRP;
        uint32_t smallestError = UINT32_MAX;
        uint32_t bestBRP = 1, bestTQCount = 4;
        uint32_t TQCount = s_mSysClock / inDesiredArbitrationBitRate / BRP;
        while ((TQCount <= (MAX_ARBITRATION_PHASE_SEGMENT_1 +
                            MAX_ARBITRATION_PHASE_SEGMENT_2 + 1)) && (BRP > 0)) {
            if ((TQCount >= 4) && (TQCount <= maxTQCount)) {
                uint32_t error = s_mSysClock - inDesiredArbitrationBitRate * TQCount * BRP;
                if (error <= smallestError) { smallestError = error; bestBRP = BRP; bestTQCount = TQCount; }
            }
            if ((TQCount >= 3) && (TQCount < maxTQCount)) {
                uint32_t error = inDesiredArbitrationBitRate * (TQCount + 1) * BRP - s_mSysClock;
                if (error <= smallestError) { smallestError = error; bestBRP = BRP; bestTQCount = TQCount + 1; }
            }
            BRP--;
            TQCount = (BRP == 0) ? (maxTQCount + 1) :
                      (s_mSysClock / inDesiredArbitrationBitRate / BRP);
        }
        uint32_t PS2 = bestTQCount / 5;
        if (PS2 == 0) PS2 = 1;
        else if (PS2 > MAX_ARBITRATION_PHASE_SEGMENT_2) PS2 = MAX_ARBITRATION_PHASE_SEGMENT_2;
        uint32_t PS1 = bestTQCount - PS2 - 1;
        if (PS1 > MAX_ARBITRATION_PHASE_SEGMENT_1) {
            PS2 += PS1 - MAX_ARBITRATION_PHASE_SEGMENT_1;
            PS1  = MAX_ARBITRATION_PHASE_SEGMENT_1;
        }
        s_mBitRatePrescaler         = (uint16_t)bestBRP;
        s_mArbitrationPhaseSegment1 = (uint16_t)PS1;
        s_mArbitrationPhaseSegment2 = (uint8_t)PS2;
        s_mArbitrationSJW           = s_mArbitrationPhaseSegment2;
        uint32_t W    = bestTQCount * inDesiredArbitrationBitRate * bestBRP;
        uint64_t diff = (s_mSysClock > W) ? (s_mSysClock - W) : (W - s_mSysClock);
        uint64_t ppm  = (uint64_t)(1000UL * 1000UL);
        s_mArbitrationBitRateClosedToDesiredRate = (diff * ppm) <= (((uint64_t)W) * inTolerancePPM);
    } else {
        const uint32_t maxDataTQCount = MAX_DATA_PHASE_SEGMENT_1 + MAX_DATA_PHASE_SEGMENT_2;
        const uint32_t desiredDataBitRate = inDesiredArbitrationBitRate *
                                            (uint32_t)(uint8_t)(s_mDataBitRateFactor);
        uint32_t smallestError = UINT32_MAX;
        uint32_t bestBRP = MAX_BRP, bestDataTQCount = maxDataTQCount;
        uint32_t dataTQCount = 4;
        uint32_t brp = s_mSysClock / desiredDataBitRate / dataTQCount;
        while ((dataTQCount <= maxDataTQCount) && (brp > 0)) {
            if (brp <= MAX_BRP) {
                uint32_t error = s_mSysClock - desiredDataBitRate * dataTQCount * brp;
                if (error <= smallestError) { smallestError = error; bestBRP = brp; bestDataTQCount = dataTQCount; }
            }
            if (brp < MAX_BRP) {
                uint32_t error = desiredDataBitRate * dataTQCount * (brp + 1) - s_mSysClock;
                if (error <= smallestError) { smallestError = error; bestBRP = brp + 1; bestDataTQCount = dataTQCount; }
            }
            dataTQCount++;
            brp = s_mSysClock / desiredDataBitRate / dataTQCount;
        }
        uint32_t dataPS2 = bestDataTQCount / 5;
        if (dataPS2 == 0) dataPS2 = 1;
        uint32_t dataPS1 = bestDataTQCount - dataPS2 - 1;
        if (dataPS1 > MAX_DATA_PHASE_SEGMENT_1) {
            dataPS2 += dataPS1 - MAX_DATA_PHASE_SEGMENT_1;
            dataPS1  = MAX_DATA_PHASE_SEGMENT_1;
        }
        int TDCO = (int)bestBRP * (int)dataPS1;
        s_mTDCO = (TDCO > 63) ? 63 : (int8_t)TDCO;
        s_mDataPhaseSegment1 = (uint8_t)dataPS1;
        s_mDataPhaseSegment2 = (uint8_t)dataPS2;
        s_mDataSJW           = s_mDataPhaseSegment2;

        uint32_t arbitrationTQCount = bestDataTQCount * (uint32_t)(uint8_t)(s_mDataBitRateFactor);
        uint32_t arbitrationPS2 = arbitrationTQCount / 5;
        if (arbitrationPS2 == 0) arbitrationPS2 = 1;
        uint32_t arbitrationPS1 = arbitrationTQCount - arbitrationPS2 - 1;
        if (arbitrationPS1 > MAX_ARBITRATION_PHASE_SEGMENT_1) {
            arbitrationPS2 += arbitrationPS1 - MAX_ARBITRATION_PHASE_SEGMENT_1;
            arbitrationPS1  = MAX_ARBITRATION_PHASE_SEGMENT_1;
        }
        s_mBitRatePrescaler         = (uint16_t)bestBRP;
        s_mArbitrationPhaseSegment1 = (uint16_t)arbitrationPS1;
        s_mArbitrationPhaseSegment2 = (uint8_t)arbitrationPS2;
        s_mArbitrationSJW           = s_mArbitrationPhaseSegment2;

        uint32_t W    = arbitrationTQCount * inDesiredArbitrationBitRate * bestBRP;
        uint64_t diff = (s_mSysClock > W) ? (s_mSysClock - W) : (W - s_mSysClock);
        uint64_t ppm  = (uint64_t)(1000UL * 1000UL);
        s_mArbitrationBitRateClosedToDesiredRate = (diff * ppm) <= (((uint64_t)W) * inTolerancePPM);
    }
    return (int)s_mArbitrationBitRateClosedToDesiredRate;
}

static int8_t mcp2518fd_BitTimeConfigureNominal(void) {
    REG_CiNBTCFG ciNbtcfg;
    ciNbtcfg.word = canControlResetValues[cREGADDR_CiNBTCFG / 4];
    ciNbtcfg.bF.BRP   = s_mBitRatePrescaler - 1;
    ciNbtcfg.bF.TSEG1 = s_mArbitrationPhaseSegment1 - 1;
    ciNbtcfg.bF.TSEG2 = s_mArbitrationPhaseSegment2 - 1;
    ciNbtcfg.bF.SJW   = s_mArbitrationSJW - 1;
    if (mcp2518fd_WriteWord(cREGADDR_CiNBTCFG, ciNbtcfg.word)) return -2;
    return 0;
}

static int8_t mcp2518fd_BitTimeConfigureData(CAN_SSP_MODE sspMode) {
    REG_CiDBTCFG ciDbtcfg;
    REG_CiTDC ciTdc;
    ciDbtcfg.word = canControlResetValues[cREGADDR_CiDBTCFG / 4];
    ciDbtcfg.bF.BRP   = s_mBitRatePrescaler - 1;
    ciDbtcfg.bF.TSEG1 = s_mDataPhaseSegment1 - 1;
    ciDbtcfg.bF.TSEG2 = s_mDataPhaseSegment2 - 1;
    ciDbtcfg.bF.SJW   = s_mDataSJW - 1;
    if (mcp2518fd_WriteWord(cREGADDR_CiDBTCFG, ciDbtcfg.word)) return -2;
    ciTdc.word = canControlResetValues[cREGADDR_CiTDC / 4];
    ciTdc.bF.TDCMode   = sspMode;
    ciTdc.bF.TDCOffset = s_mTDCO;
    if (mcp2518fd_WriteWord(cREGADDR_CiTDC, ciTdc.word)) return -3;
    return 0;
}

static int8_t mcp2518fd_BitTimeConfigure(uint32_t speedset, CAN_SSP_MODE sspMode,
                                          CAN_SYSCLK_SPEED clk) {
    s_mDesiredArbitrationBitRate = speedset & 0xFFFFFUL;
    s_mDataBitRateFactor         = (uint8_t)((speedset >> 24) & 0xFF);
    switch (clk) {
    case CAN_SYSCLK_10M: s_mSysClock = 10UL * 1000UL * 1000UL; break;
    case CAN_SYSCLK_20M: s_mSysClock = 20UL * 1000UL * 1000UL; break;
    default:             s_mSysClock = 40UL * 1000UL * 1000UL; break;
    }
    calcBittime(s_mDesiredArbitrationBitRate, 10000);
    mcp2518fd_BitTimeConfigureNominal();
    mcp2518fd_BitTimeConfigureData(sspMode);
    return 0;
}

/* ═══════════════════════════════════════════════════════════════════════════
   GPIO / mode / event helpers
   ═══════════════════════════════════════════════════════════════════════════ */

static int8_t mcp2518fd_GpioModeConfigure(GPIO_PIN_MODE gpio0, GPIO_PIN_MODE gpio1) {
    uint16_t a = cREGADDR_IOCON + 3;
    REG_IOCON iocon;
    iocon.word = 0;
    if (mcp2518fd_ReadByte(a, &iocon.byte[3])) return -1;
    iocon.bF.PinMode0 = gpio0;
    iocon.bF.PinMode1 = gpio1;
    if (mcp2518fd_WriteByte(a, iocon.byte[3])) return -2;
    return 0;
}

static int8_t mcp2518fd_TransmitChannelEventEnable(CAN_FIFO_CHANNEL channel,
                                                    CAN_TX_FIFO_EVENT flags) {
    uint16_t a = cREGADDR_CiFIFOCON + (channel * CiFIFO_OFFSET);
    REG_CiFIFOCON ciFifoCon;
    ciFifoCon.word = 0;
    if (mcp2518fd_ReadByte(a, &ciFifoCon.byte[0])) return -1;
    ciFifoCon.byte[0] |= (uint8_t)(flags & CAN_TX_FIFO_ALL_EVENTS);
    if (mcp2518fd_WriteByte(a, ciFifoCon.byte[0])) return -2;
    return 0;
}

static int8_t mcp2518fd_ReceiveChannelEventEnable(CAN_FIFO_CHANNEL channel,
                                                   CAN_RX_FIFO_EVENT flags) {
    if (channel == CAN_TXQUEUE_CH0) return -100;
    uint16_t a = cREGADDR_CiFIFOCON + (channel * CiFIFO_OFFSET);
    REG_CiFIFOCON ciFifoCon;
    ciFifoCon.word = 0;
    if (mcp2518fd_ReadByte(a, &ciFifoCon.byte[0])) return -1;
    ciFifoCon.byte[0] |= (uint8_t)(flags & CAN_RX_FIFO_ALL_EVENTS);
    if (mcp2518fd_WriteByte(a, ciFifoCon.byte[0])) return -2;
    return 0;
}

static int8_t mcp2518fd_ModuleEventEnable(CAN_MODULE_EVENT flags) {
    uint16_t a = cREGADDR_CiINTENABLE;
    REG_CiINTENABLE intEnables;
    intEnables.word = 0;
    if (mcp2518fd_ReadHalfWord(a, &intEnables.word)) return -1;
    intEnables.word |= (uint16_t)(flags & CAN_ALL_EVENTS);
    if (mcp2518fd_WriteHalfWord(a, intEnables.word)) return -2;
    return 0;
}

static int8_t mcp2518fd_OperationModeSelect(CAN_OPERATION_MODE opMode) {
    uint8_t d = 0;
    if (mcp2518fd_ReadByte(cREGADDR_CiCON + 3, &d)) return -1;
    d &= ~0x07;
    d |= (uint8_t)opMode;
    if (mcp2518fd_WriteByte(cREGADDR_CiCON + 3, d)) return -2;
    return 0;
}

static CAN_OPERATION_MODE mcp2518fd_OperationModeGet(void) {
    uint8_t d = 0;
    if (mcp2518fd_ReadByte(cREGADDR_CiCON + 2, &d)) return CAN_INVALID_MODE;
    d = (d >> 5) & 0x7;
    switch (d) {
    case CAN_NORMAL_MODE:             return CAN_NORMAL_MODE;
    case CAN_SLEEP_MODE:              return CAN_SLEEP_MODE;
    case CAN_INTERNAL_LOOPBACK_MODE:  return CAN_INTERNAL_LOOPBACK_MODE;
    case CAN_EXTERNAL_LOOPBACK_MODE:  return CAN_EXTERNAL_LOOPBACK_MODE;
    case CAN_LISTEN_ONLY_MODE:        return CAN_LISTEN_ONLY_MODE;
    case CAN_CONFIGURATION_MODE:      return CAN_CONFIGURATION_MODE;
    case CAN_CLASSIC_MODE:            return CAN_CLASSIC_MODE;
    case CAN_RESTRICTED_MODE:         return CAN_RESTRICTED_MODE;
    default:                          return CAN_INVALID_MODE;
    }
}

static int8_t mcp2518fd_TransmitChannelEventGet(CAN_FIFO_CHANNEL channel,
                                                 CAN_TX_FIFO_EVENT *flags) {
    REG_CiFIFOSTA ciFifoSta;
    ciFifoSta.word = 0;
    uint16_t a = cREGADDR_CiFIFOSTA + (channel * CiFIFO_OFFSET);
    if (mcp2518fd_ReadByte(a, &ciFifoSta.byte[0])) return -1;
    *flags = (CAN_TX_FIFO_EVENT)(ciFifoSta.byte[0] & CAN_TX_FIFO_ALL_EVENTS);
    return 0;
}

static int8_t mcp2518fd_ErrorCountStateGet(uint8_t *tec, uint8_t *rec,
                                            CAN_ERROR_STATE *flags) {
    REG_CiTREC ciTrec;
    ciTrec.word = 0;
    if (mcp2518fd_ReadWord(cREGADDR_CiTREC, &ciTrec.word)) return -1;
    *tec   = ciTrec.byte[1];
    *rec   = ciTrec.byte[0];
    *flags = (CAN_ERROR_STATE)(ciTrec.byte[2] & CAN_ERROR_ALL);
    return 0;
}

static uint32_t DRV_CANFDSPI_DlcToDataBytes(CAN_DLC dlc) {
    if (dlc < CAN_DLC_12) return (uint32_t)dlc;
    switch (dlc) {
    case CAN_DLC_12: return 12;
    case CAN_DLC_16: return 16;
    case CAN_DLC_20: return 20;
    case CAN_DLC_24: return 24;
    case CAN_DLC_32: return 32;
    case CAN_DLC_48: return 48;
    case CAN_DLC_64: return 64;
    default:         return 0;
    }
}

static int8_t mcp2518fd_TransmitChannelLoad(CAN_FIFO_CHANNEL channel,
                                             CAN_TX_MSGOBJ *txObj,
                                             uint8_t *data, uint32_t txdNumBytes,
                                             bool flush) {
    uint16_t a;
    uint32_t fifoReg[3];
    REG_CiFIFOCON ciFifoCon;
    REG_CiFIFOUA ciFifoUa;

    a = cREGADDR_CiFIFOCON + (channel * CiFIFO_OFFSET);
    if (mcp2518fd_ReadWordArray(a, fifoReg, 3)) return -1;
    ciFifoCon.word = fifoReg[0];
    if (!ciFifoCon.txBF.TxEnable) return -2;
    uint32_t dataBytesInObject = DRV_CANFDSPI_DlcToDataBytes((CAN_DLC)txObj->bF.ctrl.DLC);
    if (dataBytesInObject < txdNumBytes) return -3;

    ciFifoUa.word = fifoReg[2];
    a = (uint16_t)(ciFifoUa.bF.UserAddress + cRAMADDR_START);

    uint8_t txBuffer[MAX_MSG_SIZE];
    txBuffer[0] = txObj->byte[0]; txBuffer[1] = txObj->byte[1];
    txBuffer[2] = txObj->byte[2]; txBuffer[3] = txObj->byte[3];
    txBuffer[4] = txObj->byte[4]; txBuffer[5] = txObj->byte[5];
    txBuffer[6] = txObj->byte[6]; txBuffer[7] = txObj->byte[7];

    uint8_t i, j;
    for (i = 0; i < txdNumBytes; i++) { txBuffer[i + 8] = data[i]; }

    uint16_t n = 0;
    if (txdNumBytes % 4) {
        n = (uint16_t)(4 - (txdNumBytes % 4));
        for (j = 0; j < n; j++) { txBuffer[txdNumBytes + 8 + j] = 0; }
    }
    if (mcp2518fd_WriteByteArray(a, txBuffer, (uint16_t)(txdNumBytes + 8 + n))) return -4;
    if (mcp2518fd_TransmitChannelUpdate(channel, flush)) return -5;
    return 0;
}

static int8_t mcp2518fd_ReceiveChannelEventGet(CAN_FIFO_CHANNEL channel,
                                                CAN_RX_FIFO_EVENT *flags) {
    if (channel == CAN_TXQUEUE_CH0) return -100;
    REG_CiFIFOSTA ciFifoSta;
    ciFifoSta.word = 0;
    uint16_t a = cREGADDR_CiFIFOSTA + (channel * CiFIFO_OFFSET);
    if (mcp2518fd_ReadByte(a, &ciFifoSta.byte[0])) return -1;
    *flags = (CAN_RX_FIFO_EVENT)(ciFifoSta.byte[0] & CAN_RX_FIFO_ALL_EVENTS);
    return 0;
}

static int8_t mcp2518fd_ReceiveMessageGet(CAN_FIFO_CHANNEL channel, CAN_RX_MSGOBJ *rxObj,
                                           uint8_t *rxd_out, uint8_t nBytes) {
    uint8_t n = 0, i = 0;
    uint16_t a;
    uint32_t fifoReg[3];
    REG_CiFIFOCON ciFifoCon;
    REG_CiFIFOUA ciFifoUa;

    a = cREGADDR_CiFIFOCON + (channel * CiFIFO_OFFSET);
    if (mcp2518fd_ReadWordArray(a, fifoReg, 3)) return -1;
    ciFifoCon.word = fifoReg[0];
    ciFifoCon.txBF.TxEnable = 0;
    if (ciFifoCon.txBF.TxEnable) return -2;

    ciFifoUa.word = fifoReg[2];
    a = (uint16_t)(ciFifoUa.bF.UserAddress + cRAMADDR_START);

    n = nBytes + 8;
    if (ciFifoCon.rxBF.RxTimeStampEnable) n += 4;
    if (n % 4) n = n + 4 - (n % 4);

    uint8_t ba[MAX_MSG_SIZE];
    if (n > MAX_MSG_SIZE) n = MAX_MSG_SIZE;
    if (mcp2518fd_ReadByteArray(a, ba, n)) return -3;

    REG_t myReg;
    myReg.byte[0] = ba[0]; myReg.byte[1] = ba[1];
    myReg.byte[2] = ba[2]; myReg.byte[3] = ba[3];
    rxObj->word[0] = myReg.word;
    myReg.byte[0] = ba[4]; myReg.byte[1] = ba[5];
    myReg.byte[2] = ba[6]; myReg.byte[3] = ba[7];
    rxObj->word[1] = myReg.word;

    if (ciFifoCon.rxBF.RxTimeStampEnable) {
        myReg.byte[0] = ba[8];  myReg.byte[1] = ba[9];
        myReg.byte[2] = ba[10]; myReg.byte[3] = ba[11];
        rxObj->word[2] = myReg.word;
        for (i = 0; i < nBytes; i++) { rxd_out[i] = ba[i + 12]; }
    } else {
        rxObj->word[2] = 0;
        for (i = 0; i < nBytes; i++) { rxd_out[i] = ba[i + 8]; }
    }
    if (mcp2518fd_ReceiveChannelUpdate(channel)) return -4;
    return 0;
}

static int8_t mcp2518fd_ReceiveChannelUpdate(CAN_FIFO_CHANNEL channel) {
    uint16_t a = cREGADDR_CiFIFOCON + (channel * CiFIFO_OFFSET) + 1;
    REG_CiFIFOCON ciFifoCon;
    ciFifoCon.word = 0;
    ciFifoCon.rxBF.UINC = 1;
    return mcp2518fd_WriteByte(a, ciFifoCon.byte[1]);
}

static int8_t mcp2518fd_TransmitChannelUpdate(CAN_FIFO_CHANNEL channel, bool flush) {
    uint16_t a = cREGADDR_CiFIFOCON + (channel * CiFIFO_OFFSET) + 1;
    REG_CiFIFOCON ciFifoCon;
    ciFifoCon.word = 0;
    ciFifoCon.txBF.UINC = 1;
    if (flush) ciFifoCon.txBF.TxRequest = 1;
    if (mcp2518fd_WriteByte(a, ciFifoCon.byte[1])) return -1;
    return 0;
}

static int8_t mcp2518fd_ReceiveChannelStatusGet(CAN_FIFO_CHANNEL channel,
                                                 CAN_RX_FIFO_STATUS *status) {
    REG_CiFIFOSTA ciFifoSta;
    ciFifoSta.word = 0;
    uint16_t a = cREGADDR_CiFIFOSTA + (channel * CiFIFO_OFFSET);
    if (mcp2518fd_ReadByte(a, &ciFifoSta.byte[0])) return -1;
    *status = (CAN_RX_FIFO_STATUS)(ciFifoSta.byte[0] & 0x0F);
    return 0;
}

static int8_t mcp2518fd_ErrorStateGet(CAN_ERROR_STATE *flags) {
    uint8_t f = 0;
    if (mcp2518fd_ReadByte(cREGADDR_CiTREC + 2, &f)) return -1;
    *flags = (CAN_ERROR_STATE)(f & CAN_ERROR_ALL);
    return 0;
}

static int8_t mcp2518fd_ModuleEventRxCodeGet(CAN_RXCODE *rxCode) {
    uint8_t rxCodeByte = 0;
    if (mcp2518fd_ReadByte(cREGADDR_CiVEC + 3, &rxCodeByte)) return -1;
    if ((rxCodeByte < CAN_RXCODE_TOTAL_CHANNELS) || (rxCodeByte == CAN_RXCODE_NO_INT))
        *rxCode = (CAN_RXCODE)rxCodeByte;
    else
        *rxCode = CAN_RXCODE_RESERVED;
    return 0;
}

static int8_t mcp2518fd_ModuleEventTxCodeGet(CAN_TXCODE *txCode) {
    uint8_t txCodeByte = 0;
    if (mcp2518fd_ReadByte(cREGADDR_CiVEC + 2, &txCodeByte)) return -1;
    if ((txCodeByte < CAN_TXCODE_TOTAL_CHANNELS) || (txCodeByte == CAN_TXCODE_NO_INT))
        *txCode = (CAN_TXCODE)txCodeByte;
    else
        *txCode = CAN_TXCODE_RESERVED;
    return 0;
}

static int8_t mcp2518fd_TransmitChannelEventAttemptClear(CAN_FIFO_CHANNEL channel) {
    uint16_t a = cREGADDR_CiFIFOSTA + (channel * CiFIFO_OFFSET);
    REG_CiFIFOSTA ciFifoSta;
    ciFifoSta.word = 0;
    if (mcp2518fd_ReadByte(a, &ciFifoSta.byte[0])) return -1;
    ciFifoSta.byte[0] &= (uint8_t)~CAN_TX_FIFO_ATTEMPTS_EXHAUSTED_EVENT;
    if (mcp2518fd_WriteByte(a, ciFifoSta.byte[0])) return -2;
    return 0;
}

static int8_t mcp2518fd_LowPowerModeEnable(void) {
    uint8_t d = 0;
    if (mcp2518fd_ReadByte(cREGADDR_OSC, &d)) return -1;
    d |= 0x08;
    if (mcp2518fd_WriteByte(cREGADDR_OSC, d)) return -2;
    return 0;
}

static int8_t mcp2518fd_LowPowerModeDisable(void) {
    uint8_t d = 0;
    if (mcp2518fd_ReadByte(cREGADDR_OSC, &d)) return -1;
    d &= ~0x08;
    if (mcp2518fd_WriteByte(cREGADDR_OSC, d)) return -2;
    return 0;
}

/* ═══════════════════════════════════════════════════════════════════════════
   TX queue
   ═══════════════════════════════════════════════════════════════════════════ */

static void mcp2518fd_TransmitMessageQueue(void) {
    uint8_t attempts = MAX_TXQUEUE_ATTEMPTS;
    CAN_ERROR_STATE errorFlags;
    uint8_t tec, rec;
    do {
        mcp2518fd_TransmitChannelEventGet(APP_TX_FIFO, &s_txFlags);
        if (attempts == 0) {
            Nop(); Nop();
            mcp2518fd_ErrorCountStateGet(&tec, &rec, &errorFlags);
            return;
        }
        attempts--;
    } while (!(s_txFlags & CAN_TX_FIFO_NOT_FULL_EVENT));
    uint8_t n = (uint8_t)DRV_CANFDSPI_DlcToDataBytes((CAN_DLC)s_txObj.bF.ctrl.DLC);
    mcp2518fd_TransmitChannelLoad(APP_TX_FIFO, &s_txObj, s_txd, n, true);
}

/* ═══════════════════════════════════════════════════════════════════════════
   Private send / receive helpers
   ═══════════════════════════════════════════════════════════════════════════ */

static uint8_t priv_sendMsg(const uint8_t *buf, uint8_t len, unsigned long id,
                             uint8_t ext, uint8_t rtr, bool wait_sent) {
    (void)wait_sent;
    int i;
    s_txObj.word[0] = 0;
    s_txObj.word[1] = 0;
    s_txObj.bF.ctrl.RTR = rtr ? 1u : 0u;
    if (rtr && len > CAN_DLC_8) len = CAN_DLC_8;
    s_txObj.bF.ctrl.DLC = len;
    s_txObj.bF.ctrl.IDE = ext ? 1u : 0u;
    if (ext) {
        s_txObj.bF.id.SID = (id >> 18) & 0x7FF;
        s_txObj.bF.id.EID = id & 0x3FFFF;
    } else {
        s_txObj.bF.id.SID = id;
    }
    s_txObj.bF.ctrl.BRS = 1;
    s_txObj.bF.ctrl.FDF = (len > 8) ? 1u : 0u;
    uint8_t n = (uint8_t)DRV_CANFDSPI_DlcToDataBytes((CAN_DLC)s_txObj.bF.ctrl.DLC);
    for (i = 0; i < n; i++) { s_txd[i] = buf[i]; }
    mcp2518fd_TransmitMessageQueue();
    return 0;
}

static uint8_t priv_readMsgBufID(volatile uint8_t *len, volatile uint8_t *buf) {
    mcp2518fd_ReceiveMessageGet(APP_RX_FIFO, &s_rxObj, s_rxd, MAX_DATA_BYTES);
    s_ext_flg = (uint8_t)s_rxObj.bF.ctrl.IDE;
    s_can_id  = s_ext_flg
                ? (s_rxObj.bF.id.EID | ((unsigned long)s_rxObj.bF.id.SID << 18))
                :  s_rxObj.bF.id.SID;
    s_rtr = (uint8_t)s_rxObj.bF.ctrl.RTR;
    uint8_t n = (uint8_t)DRV_CANFDSPI_DlcToDataBytes((CAN_DLC)s_rxObj.bF.ctrl.DLC);
    if (len) *len = n;
    for (int i = 0; i < n; i++) { buf[i] = s_rxd[i]; }
    return 0;
}

/* ═══════════════════════════════════════════════════════════════════════════
   Driver init
   ═══════════════════════════════════════════════════════════════════════════ */

static uint32_t bittime_compat_to_mcp2518fd(uint32_t speedset) {
    if (speedset > 0x100) return speedset;
    switch (speedset) {
    case CAN_5KBPS:    return CANFD_BITRATE(   5000UL, 0);
    case CAN_10KBPS:   return CANFD_BITRATE(  10000UL, 0);
    case CAN_20KBPS:   return CANFD_BITRATE(  20000UL, 0);
    case CAN_25KBPS:   return CANFD_BITRATE(  25000UL, 0);
    case CAN_31K25BPS: return CANFD_BITRATE(  31250UL, 0);
    case CAN_33KBPS:   return CANFD_BITRATE(  33000UL, 0);
    case CAN_40KBPS:   return CANFD_BITRATE(  40000UL, 0);
    case CAN_50KBPS:   return CANFD_BITRATE(  50000UL, 0);
    case CAN_80KBPS:   return CANFD_BITRATE(  80000UL, 0);
    case CAN_83K3BPS:  return CANFD_BITRATE(  83300UL, 0);
    case CAN_95KBPS:   return CANFD_BITRATE(  95000UL, 0);
    case CAN_100KBPS:  return CANFD_BITRATE( 100000UL, 0);
    case CAN_125KBPS:  return CANFD_BITRATE( 125000UL, 0);
    case CAN_200KBPS:  return CANFD_BITRATE( 200000UL, 0);
    case CAN_250KBPS:  return CANFD_BITRATE( 250000UL, 0);
    default:
    case CAN_500KBPS:  return CANFD_BITRATE( 500000UL, 0);
    case CAN_666KBPS:  return CANFD_BITRATE( 666000UL, 0);
    case CAN_800KBPS:  return CANFD_BITRATE( 800000UL, 0);
    case CAN_1000KBPS: return CANFD_BITRATE(1000000UL, 0);
    }
}

static uint8_t mcp2518fd_drv_init(uint32_t speedset, uint8_t clock) {
    mcp2518fd_reset();
    mcp2518fd_EccEnable();
    mcp2518fd_RamInit(0xff);

    mcp2518fd_ConfigureObjectReset(&s_config);
    s_config.IsoCrcEnable = 1;
    s_config.StoreInTEF   = 0;
    mcp2518fd_Configure(&s_config);

    mcp2518fd_TransmitChannelConfigureObjectReset(&s_txConfig);
    s_txConfig.FifoSize    = 7;
    s_txConfig.PayLoadSize = CAN_PLSIZE_64;
    s_txConfig.TxPriority  = 1;
    mcp2518fd_TransmitChannelConfigure(APP_TX_FIFO, &s_txConfig);

    mcp2518fd_ReceiveChannelConfigureObjectReset(&s_rxConfig);
    s_rxConfig.FifoSize    = 15;
    s_rxConfig.PayLoadSize = CAN_PLSIZE_64;
    mcp2518fd_ReceiveChannelConfigure(APP_RX_FIFO, &s_rxConfig);

    s_fObj.word = 0;
    mcp2518fd_FilterObjectConfigure(CAN_FILTER0, &s_fObj.bF);
    s_mObj.word = 0;
    mcp2518fd_FilterMaskConfigure(CAN_FILTER0, &s_mObj.bF);
    mcp2518fd_FilterToFifoLink(CAN_FILTER0, APP_RX_FIFO, true);

    mcp2518fd_BitTimeConfigure(speedset, CAN_SSP_MODE_AUTO, (CAN_SYSCLK_SPEED)clock);
    mcp2518fd_GpioModeConfigure(GPIO_MODE_INT, GPIO_MODE_INT);
    mcp2518fd_ReceiveChannelEventEnable(APP_RX_FIFO, CAN_RX_FIFO_NOT_EMPTY_EVENT);
    mcp2518fd_ModuleEventEnable((CAN_MODULE_EVENT)(CAN_TX_EVENT | CAN_RX_EVENT));

    mcp2518fd_set_mode((uint8_t)s_mcpMode);
    return 0;
}

/* ═══════════════════════════════════════════════════════════════════════════
   Public API
   ═══════════════════════════════════════════════════════════════════════════ */

uint8_t mcp2518fd_begin(uint32_t speedset, uint8_t clockset) {
    speedset = bittime_compat_to_mcp2518fd(speedset);
    return mcp2518fd_drv_init(speedset, clockset);
}

void mcp2518fd_set_mode(uint8_t opMode) {
    if ((CAN_OPERATION_MODE)opMode != CAN_SLEEP_MODE)
        s_mcpMode = (CAN_OPERATION_MODE)opMode;
    mcp2518fd_OperationModeSelect(s_mcpMode);
}

uint8_t mcp2518fd_get_mode(void) {
    return (uint8_t)mcp2518fd_OperationModeGet();
}

uint8_t mcp2518fd_check_receive(void) {
    CAN_RX_FIFO_STATUS status;
    mcp2518fd_ReceiveChannelStatusGet(APP_RX_FIFO, &status);
    return (uint8_t)(status & CAN_RX_FIFO_NOT_EMPTY_EVENT) + 2;
}

uint8_t mcp2518fd_read_msg(unsigned long *id, uint8_t *len, uint8_t *buf) {
    uint8_t r = priv_readMsgBufID((volatile uint8_t *)len, (volatile uint8_t *)buf);
    if (id) *id = s_can_id;
    return r;
}

uint8_t mcp2518fd_send_msg(unsigned long id, uint8_t ext, uint8_t rtr,
                            uint8_t len, const uint8_t *buf) {
    return priv_sendMsg(buf, len, id, ext, rtr, true);
}

uint8_t mcp2518fd_check_error(uint8_t *err_ptr) {
    CAN_ERROR_STATE flags;
    mcp2518fd_ErrorStateGet(&flags);
    if (err_ptr) *err_ptr = (uint8_t)flags;
    return (uint8_t)flags;
}

unsigned long mcp2518fd_get_can_id(void)        { return s_can_id;  }
uint8_t       mcp2518fd_is_remote_request(void) { return s_rtr;     }
uint8_t       mcp2518fd_is_extended_frame(void) { return s_ext_flg; }

void mcp2518fd_enable_tx_interrupt(bool enable) {
    if (enable) mcp2518fd_ModuleEventEnable(CAN_TX_EVENT);
}

uint8_t mcp2518fd_init_mask(uint8_t num, uint8_t ext, unsigned long ulData) {
    mcp2518fd_OperationModeSelect(CAN_CONFIGURATION_MODE);
    mcp2518fd_FilterToFifoLink((CAN_FILTER)num, APP_RX_FIFO, false);
    s_mObj.word   = 0;
    s_mObj.bF.MSID = (uint32_t)ulData;
    s_mObj.bF.MIDE = ext;
    int8_t err = mcp2518fd_FilterMaskConfigure((CAN_FILTER)num, &s_mObj.bF);
    mcp2518fd_FilterToFifoLink((CAN_FILTER)num, APP_RX_FIFO, true);
    mcp2518fd_OperationModeSelect(s_mcpMode);
    return (uint8_t)err;
}

uint8_t mcp2518fd_init_filt(uint8_t num, uint8_t ext, unsigned long ulData) {
    int8_t err = mcp2518fd_OperationModeSelect(CAN_CONFIGURATION_MODE);
    mcp2518fd_FilterToFifoLink((CAN_FILTER)num, APP_RX_FIFO, false);
    s_fObj.word = 0;
    if (!ext) s_fObj.bF.SID = (uint32_t)ulData;
    else      s_fObj.bF.EID = (uint32_t)ulData;
    s_fObj.bF.EXIDE = ext ? 1u : 0u;
    mcp2518fd_FilterObjectConfigure((CAN_FILTER)num, &s_fObj.bF);
    mcp2518fd_FilterToFifoLink((CAN_FILTER)num, APP_RX_FIFO, true);
    mcp2518fd_OperationModeSelect(s_mcpMode);
    return (uint8_t)err;
}

void mcp2518fd_set_sleep_wakeup(uint8_t enable) {
    if (enable) mcp2518fd_LowPowerModeEnable();
    else        mcp2518fd_LowPowerModeDisable();
}

uint8_t mcp2518fd_sleep(void) {
    if (mcp2518fd_get_mode() != (uint8_t)CAN_SLEEP_MODE)
        return (uint8_t)mcp2518fd_OperationModeSelect(CAN_SLEEP_MODE);
    return CAN_OK;
}

uint8_t mcp2518fd_wake(void) {
    if (mcp2518fd_get_mode() != (uint8_t)s_mcpMode)
        return (uint8_t)mcp2518fd_OperationModeSelect(s_mcpMode);
    return CAN_OK;
}

/* ═══════════════════════════════════════════════════════════════════════════
   CANFD DLC helpers
   ═══════════════════════════════════════════════════════════════════════════ */

uint8_t canfd_dlc2len(uint8_t dlc) {
    if (dlc <= CAN_DLC_8) return dlc;
    switch ((CAN_DLC)dlc) {
    case CAN_DLC_12: return 12;
    case CAN_DLC_16: return 16;
    case CAN_DLC_20: return 20;
    case CAN_DLC_24: return 24;
    case CAN_DLC_32: return 32;
    case CAN_DLC_48: return 48;
    default:
    case CAN_DLC_64: return 64;
    }
}

uint8_t canfd_len2dlc(uint8_t len) {
    if (len <= (uint8_t)CAN_DLC_8) return len;
    if (len <= 12) return (uint8_t)CAN_DLC_12;
    if (len <= 16) return (uint8_t)CAN_DLC_16;
    if (len <= 20) return (uint8_t)CAN_DLC_20;
    if (len <= 24) return (uint8_t)CAN_DLC_24;
    if (len <= 32) return (uint8_t)CAN_DLC_32;
    if (len <= 48) return (uint8_t)CAN_DLC_48;
    return (uint8_t)CAN_DLC_64;
}
