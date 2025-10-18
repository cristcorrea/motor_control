#include "modbus_rtu.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include <string.h>
#include <inttypes.h>
#include "esp_log.h"
#include "esp_check.h"

static const char *TAG = "MODBUS_RTU";

// 8N1 ≈ 10 bits/byte (+4 bytes margen)
static inline uint32_t calc_tx_wait_ms(size_t nbytes, uint32_t baud)
{
    uint32_t bits = (uint32_t)(nbytes + 4) * 10;
    uint32_t ms = (bits * 1000U + baud - 1) / baud; // ceil
    if (ms < 20)  ms = 20;
    if (ms > 500) ms = 500;
    return ms;
}

static esp_err_t mb_send(uart_port_t uart_num, const uint8_t *data, size_t len, uint32_t baud)
{
    if (!data || !len) return ESP_ERR_INVALID_ARG;

    size_t sent = 0;
    while (sent < len) {
        int w = uart_write_bytes(uart_num, (const char*)data + sent, len - sent);
        if (w < 0) return ESP_FAIL;
        sent += (size_t)w;
    }

    uint32_t tx_ms = calc_tx_wait_ms(len, baud);
    esp_err_t wait = uart_wait_tx_done(uart_num, pdMS_TO_TICKS(tx_ms));
    if (wait != ESP_OK) {
        // usar PRIu32 para no disparar -Wformat con este toolchain
        ESP_LOGW(TAG, "TX wait timed out (%" PRIu32 " ms), la trama igual salió", tx_ms);
    }
    return ESP_OK;
}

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
    ESP_RETURN_ON_FALSE(ctx,  ESP_ERR_INVALID_ARG, TAG, "ctx null");
    ESP_RETURN_ON_FALSE(user, ESP_ERR_INVALID_ARG, TAG, "cfg null");

    modbus_rtu_cfg_t cfg = *user;

    if (cfg.uart_num < 0) cfg.uart_num = CONFIG_RS485_UART_NUM;
    if (cfg.tx_io   < 0)  cfg.tx_io    = CONFIG_RS485_TX_PIN;
    if (cfg.rx_io   < 0)  cfg.rx_io    = CONFIG_RS485_RX_PIN;
#if CONFIG_RS485_RTS_AS_DE
    if (cfg.rts_io  < 0)  cfg.rts_io   = CONFIG_RS485_RTS_PIN;
    cfg.use_rs485_hw = true;
#endif
    if (cfg.baudrate <= 0) cfg.baudrate = CONFIG_RS485_BAUD;

    // Paridad
    switch (CONFIG_RS485_PARITY) {
        case 1: cfg.parity = UART_PARITY_ODD;  break;
        case 2: cfg.parity = UART_PARITY_EVEN; break;
        default: cfg.parity = UART_PARITY_DISABLE; break;
    }
    // Stop bits
    cfg.stop_bits = (CONFIG_RS485_STOP_BITS == 2) ? UART_STOP_BITS_2 : UART_STOP_BITS_1;

    if (cfg.timeout_ms == 0) cfg.timeout_ms = CONFIG_MODBUS_DEFAULT_TIMEOUT_MS;
    if (cfg.retries    == 0) cfg.retries    = CONFIG_MODBUS_DEFAULT_RETRIES;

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
        // Con MAX13487/autodirection no usamos RTS/DE.
    }

    return ESP_OK;
}

esp_err_t modbus_rtu_deinit(modbus_rtu_master_t *ctx)
{
    if (!ctx) return ESP_OK;
    uart_driver_delete(ctx->cfg.uart_num);
    return ESP_OK;
}

esp_err_t modbus_read_holding_regs(modbus_rtu_master_t *ctx, uint8_t id,
                                   uint16_t addr, uint16_t qty, uint16_t *out)
{
    ESP_RETURN_ON_FALSE(ctx && out && qty, ESP_ERR_INVALID_ARG, TAG, "args");

    uint8_t pdu[5];
    pdu[0] = 0x03;
    pdu[1] = addr >> 8; pdu[2] = addr & 0xFF;
    pdu[3] = qty  >> 8; pdu[4] = qty  & 0xFF;

    // ADU = [id][pdu...][CRClo][CRChi]
    uint8_t adu[1 + sizeof(pdu) + 2];
    adu[0] = id;
    memcpy(&adu[1], pdu, sizeof(pdu));
    uint16_t crc = mb_crc16(adu, 1 + sizeof(pdu));
    adu[1 + sizeof(pdu) + 0] = (uint8_t)(crc & 0xFF);
    adu[1 + sizeof(pdu) + 1] = (uint8_t)(crc >> 8);

    ESP_RETURN_ON_ERROR(uart_flush_input(ctx->cfg.uart_num), TAG, "flush");
    ESP_RETURN_ON_ERROR(
        mb_send(ctx->cfg.uart_num, adu, sizeof(adu), ctx->cfg.baudrate),
        TAG, "write"
    );

    uint8_t rx[256];
    int tmo = (int)ctx->cfg.timeout_ms;
    int got = 0;
    while (tmo > 0 && got < (int)sizeof(rx)) {
        int n = uart_read_bytes(ctx->cfg.uart_num, rx + got, sizeof(rx) - got, pdMS_TO_TICKS(10));
        if (n > 0) got += n;
        tmo -= 10;
        // (Opcional: cortar cuando rx[2] (byte count) esté completo)
    }
    if (got < 5) return ESP_ERR_TIMEOUT;

    // Verificar CRC
    uint16_t rcrc = (uint16_t)((rx[got-1] << 8) | rx[got-2]);
    if (mb_crc16(rx, got-2) != rcrc) return ESP_ERR_INVALID_CRC;

    // Parseo simple (func 0x03)
    if (rx[1] != 0x03) return ESP_ERR_INVALID_RESPONSE;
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
    ESP_RETURN_ON_FALSE(ctx, ESP_ERR_INVALID_ARG, TAG, "ctx null");

    uint8_t pdu[5] = {0x06, addr >> 8, addr & 0xFF, value >> 8, value & 0xFF};
    uint8_t adu[1 + sizeof(pdu) + 2];

    adu[0] = id;
    memcpy(&adu[1], pdu, sizeof(pdu));
    uint16_t crc = mb_crc16(adu, 1 + sizeof(pdu));
    adu[1 + sizeof(pdu) + 0] = (uint8_t)(crc & 0xFF);
    adu[1 + sizeof(pdu) + 1] = (uint8_t)(crc >> 8);

    ESP_RETURN_ON_ERROR(uart_flush_input(ctx->cfg.uart_num), TAG, "flush");
    ESP_RETURN_ON_ERROR(
        mb_send(ctx->cfg.uart_num, adu, sizeof(adu), ctx->cfg.baudrate),
        TAG, "write"
    );

    // Si no hay esclavo, esto va a devolver timeout y está bien para el sniffing:
    uint8_t rx[256];
    int got = uart_read_bytes(ctx->cfg.uart_num, rx, sizeof(rx), pdMS_TO_TICKS(ctx->cfg.timeout_ms));
    if (got < 8) return ESP_ERR_TIMEOUT;
    if (mb_crc16(rx, got-2) != (uint16_t)((rx[got-1] << 8) | rx[got-2])) return ESP_ERR_INVALID_CRC;
    // La eco-respuesta de 0x06 debe repetir addr y value (puedes validarlo aquí si querés).
    return ESP_OK;
}

esp_err_t modbus_write_multiple_regs(modbus_rtu_master_t *ctx, uint8_t id,
                                     uint16_t addr, uint16_t qty, const uint16_t *values)
{
    (void)ctx; (void)id; (void)addr; (void)qty; (void)values;
    return ESP_ERR_NOT_SUPPORTED; // completar luego
}

esp_err_t modbus_send_dummy(modbus_rtu_master_t *ctx, uint8_t slave_id)
{
    ESP_RETURN_ON_FALSE(ctx, ESP_ERR_INVALID_ARG, TAG, "ctx null");

    // PDU (0x06): [Func=0x06][AddrHi][AddrLo][ValHi][ValLo]
    uint8_t pdu[5] = { 0x06, 0x12, 0x34, 0xAB, 0xCD };

    uint8_t adu[1 + sizeof(pdu) + 2];
    adu[0] = slave_id;
    memcpy(&adu[1], pdu, sizeof(pdu));

    uint16_t crc = mb_crc16(adu, 1 + sizeof(pdu));
    adu[1 + sizeof(pdu) + 0] = (uint8_t)(crc & 0xFF);      // CRC lo
    adu[1 + sizeof(pdu) + 1] = (uint8_t)(crc >> 8);        // CRC hi

    ESP_RETURN_ON_ERROR(uart_flush_input(ctx->cfg.uart_num), TAG, "flush");
    ESP_RETURN_ON_ERROR(
        mb_send(ctx->cfg.uart_num, adu, sizeof(adu), ctx->cfg.baudrate),
        TAG, "write"
    );
    return ESP_OK;
}
