#include "modbus_rtu.h"
#include "esp_check.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <string.h>

static const char *TAG = "MODBUS_RTU";

static uint16_t mb_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) {
            if (crc & 1) crc = (crc >> 1) ^ 0xA001;
            else crc >>= 1;
        }
    }
    return crc;
}

esp_err_t modbus_rtu_init(modbus_rtu_master_t *ctx, const modbus_rtu_cfg_t *user)
{
    ESP_RETURN_ON_FALSE(ctx, ESP_ERR_INVALID_ARG, TAG, "ctx null");
    modbus_rtu_cfg_t cfg = *user;

    if (cfg.uart_num < 0) cfg.uart_num = CONFIG_RS485_UART_NUM;
    if (cfg.tx_io < 0)    cfg.tx_io    = CONFIG_RS485_TX_PIN;
    if (cfg.rx_io < 0)    cfg.rx_io    = CONFIG_RS485_RX_PIN;
#if CONFIG_RS485_RTS_AS_DE
    if (cfg.rts_io < 0)   cfg.rts_io   = CONFIG_RS485_RTS_PIN;
    cfg.use_rs485_hw = true;
#endif
    if (cfg.baudrate <= 0) cfg.baudrate = CONFIG_RS485_BAUD;

    // Paridad
    switch (CONFIG_RS485_PARITY) {
        case 1: cfg.parity = UART_PARITY_ODD; break;
        case 2: cfg.parity = UART_PARITY_EVEN; break;
        default: cfg.parity = UART_PARITY_DISABLE; break;
    }
    // Stop bits
    cfg.stop_bits = (CONFIG_RS485_STOP_BITS == 2) ? UART_STOP_BITS_2 : UART_STOP_BITS_1;

    if (cfg.timeout_ms == 0) cfg.timeout_ms = CONFIG_MODBUS_DEFAULT_TIMEOUT_MS;
    if (cfg.retries == 0)     cfg.retries    = CONFIG_MODBUS_DEFAULT_RETRIES;

    ctx->cfg = cfg;

    uart_config_t ucfg = {
        .baud_rate = cfg.baudrate,
        .data_bits = UART_DATA_8_BITS,
        .parity    = cfg.parity,
        .stop_bits = cfg.stop_bits,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_RETURN_ON_ERROR(uart_driver_install(cfg.uart_num, 256, 256, 0, NULL, 0), TAG, "uart_driver_install");
    ESP_RETURN_ON_ERROR(uart_param_config(cfg.uart_num, &ucfg), TAG, "uart_param_config");
    ESP_RETURN_ON_ERROR(uart_set_pin(cfg.uart_num, cfg.tx_io, cfg.rx_io,
                                     cfg.use_rs485_hw ? cfg.rts_io : UART_PIN_NO_CHANGE,
                                     UART_PIN_NO_CHANGE), TAG, "uart_set_pin");

    if (cfg.use_rs485_hw) {
        ESP_RETURN_ON_ERROR(uart_set_mode(cfg.uart_num, UART_MODE_RS485_HALF_DUPLEX), TAG, "rs485 mode");
        // El driver controla DE por RTS automáticamente.
    } else {
        ESP_RETURN_ON_ERROR(uart_set_mode(cfg.uart_num, UART_MODE_UART), TAG, "uart mode");
        // (Si no usas HW RS485, aquí implementarías manejo manual de DE/RE con un GPIO)
    }

    return ESP_OK;
}

esp_err_t modbus_rtu_deinit(modbus_rtu_master_t *ctx)
{
    if (!ctx) return ESP_OK;
    uart_driver_delete(ctx->cfg.uart_num);
    return ESP_OK;
}

// —— Helpers de TX/RX con timeout (bloqueantes)
static esp_err_t mb_txrx(modbus_rtu_master_t *ctx, const uint8_t *pdu, size_t pdu_len,
                         uint8_t *rx, size_t rx_max, size_t *rx_len)
{
    // Armar ADU (addr + PDU + CRC)
    uint8_t adu[256];
    if (pdu_len + 3 > sizeof(adu)) return ESP_ERR_NO_MEM;
    memcpy(&adu[1], pdu, pdu_len);
    // Nota: el primer byte (adu[0]) se pone fuera (el caller lo setea con el slave id)

    // TX
    ESP_RETURN_ON_ERROR(uart_flush_input(ctx->cfg.uart_num), TAG, "flush");
    ESP_RETURN_ON_ERROR(uart_write_bytes(ctx->cfg.uart_num, (const char*)adu, pdu_len+3), TAG, "write");
    ESP_RETURN_ON_ERROR(uart_wait_tx_done(ctx->cfg.uart_num, pdMS_TO_TICKS(ctx->cfg.timeout_ms)), TAG, "txdone");

    // RX — leer hasta tener al menos addr, func, len/datos y CRC; aquí simplificado:
    int tmo = (int)ctx->cfg.timeout_ms;
    int got = 0;
    while (tmo > 0 && got < (int)rx_max) {
        int n = uart_read_bytes(ctx->cfg.uart_num, rx + got, rx_max - got, pdMS_TO_TICKS(10));
        if (n > 0) got += n;
        tmo -= 10;
        // (Podrías romper antes si ya tienes longitud esperada según función)
    }
    if (rx_len) *rx_len = got;
    return (got > 0) ? ESP_OK : ESP_ERR_TIMEOUT;
}

// Implementaciones públicas (muy abreviadas, dejan claro el patrón)
esp_err_t modbus_read_holding_regs(modbus_rtu_master_t *ctx, uint8_t id,
                                   uint16_t addr, uint16_t qty, uint16_t *out)
{
    uint8_t pdu[5];
    pdu[0] = 0x03;
    pdu[1] = addr >> 8; pdu[2] = addr & 0xFF;
    pdu[3] = qty  >> 8; pdu[4] = qty  & 0xFF;

    // Armar ADU local para CRC correcto:
    uint8_t adu[256];
    adu[0] = id;
    memcpy(&adu[1], pdu, sizeof(pdu));
    uint16_t crc = mb_crc16(adu, 1 + sizeof(pdu));
    adu[1 + sizeof(pdu)] = crc & 0xFF;
    adu[2 + sizeof(pdu)] = crc >> 8;

    uint8_t rx[256]; size_t rxn = 0;
    ESP_RETURN_ON_ERROR(uart_flush_input(ctx->cfg.uart_num), TAG, "flush");
    ESP_RETURN_ON_ERROR(uart_write_bytes(ctx->cfg.uart_num, (const char*)adu, 1+sizeof(pdu)+2), TAG, "write");
    ESP_RETURN_ON_ERROR(uart_wait_tx_done(ctx->cfg.uart_num, pdMS_TO_TICKS(ctx->cfg.timeout_ms)), TAG, "txdone");

    int tmo = (int)ctx->cfg.timeout_ms;
    int got = 0;
    while (tmo > 0 && got < (int)sizeof(rx)) {
        int n = uart_read_bytes(ctx->cfg.uart_num, rx + got, sizeof(rx) - got, pdMS_TO_TICKS(10));
        if (n > 0) got += n;
        tmo -= 10;
        if (got >= 5 && rx[1] == 0x03) { /* podrías verificar byte count y cortar */ }
    }
    if (got < 5) return ESP_ERR_TIMEOUT;

    // Verificar CRC
    uint16_t rcrc = (rx[got-1] << 8) | rx[got-2];
    if (mb_crc16(rx, got-2) != rcrc) return ESP_ERR_INVALID_CRC;

    // Parseo simple (func 0x03): rx[2] = byte count
    uint8_t bc = rx[2];
    if (bc != qty * 2) return ESP_ERR_INVALID_SIZE;

    for (int i = 0; i < qty; ++i) {
        out[i] = ((uint16_t)rx[3 + 2*i] << 8) | rx[4 + 2*i];
    }
    return ESP_OK;
}

esp_err_t modbus_write_single_reg(modbus_rtu_master_t *ctx, uint8_t id,
                                  uint16_t addr, uint16_t value)
{
    uint8_t pdu[5] = {0x06, addr >> 8, addr & 0xFF, value >> 8, value & 0xFF};
    uint8_t adu[256];
    adu[0] = id;
    memcpy(&adu[1], pdu, sizeof(pdu));
    uint16_t crc = mb_crc16(adu, 1 + sizeof(pdu));
    adu[1 + sizeof(pdu)] = crc & 0xFF;
    adu[2 + sizeof(pdu)] = crc >> 8;

    ESP_RETURN_ON_ERROR(uart_flush_input(ctx->cfg.uart_num), TAG, "flush");
    ESP_RETURN_ON_ERROR(uart_write_bytes(ctx->cfg.uart_num, (const char*)adu, 1+sizeof(pdu)+2), TAG, "write");
    ESP_RETURN_ON_ERROR(uart_wait_tx_done(ctx->cfg.uart_num, pdMS_TO_TICKS(ctx->cfg.timeout_ms)), TAG, "txdone");

    uint8_t rx[256]; int got = uart_read_bytes(ctx->cfg.uart_num, rx, sizeof(rx), pdMS_TO_TICKS(ctx->cfg.timeout_ms));
    if (got < 8) return ESP_ERR_TIMEOUT;
    if (mb_crc16(rx, got-2) != ((rx[got-1]<<8)|rx[got-2])) return ESP_ERR_INVALID_CRC;
    // La eco-respuesta de 0x06 debe repetir addr y value
    return ESP_OK;
}

esp_err_t modbus_write_multiple_regs(modbus_rtu_master_t *ctx, uint8_t id,
                                     uint16_t addr, uint16_t qty, const uint16_t *values)
{
    // (Similar: función 0x10 con byte count y payload)
    return ESP_ERR_NOT_SUPPORTED; // completar luego
}


esp_err_t modbus_send_dummy(modbus_rtu_master_t *ctx, uint8_t slave_id)
{
    if (!ctx) return ESP_ERR_INVALID_ARG;

    // ADU: [ID][PDU...][CRClo][CRChi]
    // PDU (0x06): [Func=0x06][AddrHi][AddrLo][ValHi][ValLo]
    uint8_t pdu[5] = { 0x06, 0x12, 0x34, 0xAB, 0xCD };

    uint8_t adu[1 + sizeof(pdu) + 2];
    adu[0] = slave_id;
    memcpy(&adu[1], pdu, sizeof(pdu));

    uint16_t crc = mb_crc16(adu, 1 + sizeof(pdu));
    adu[1 + sizeof(pdu) + 0] = (uint8_t)(crc & 0xFF);      // CRC lo
    adu[1 + sizeof(pdu) + 1] = (uint8_t)((crc >> 8) & 0xFF); // CRC hi

    // Limpia RX y transmite
    ESP_RETURN_ON_ERROR(uart_flush_input(ctx->cfg.uart_num), TAG, "flush");
    int wr = uart_write_bytes(ctx->cfg.uart_num, (const char*)adu, sizeof(adu));
    if (wr != (int)sizeof(adu)) return ESP_FAIL;

    // Espera a que vacíe el FIFO (DE se gestiona en HW si usas RS485_HALF_DUPLEX)
    ESP_RETURN_ON_ERROR(uart_wait_tx_done(ctx->cfg.uart_num, pdMS_TO_TICKS(ctx->cfg.timeout_ms)), TAG, "txdone");
    return ESP_OK;
}
