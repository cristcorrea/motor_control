#pragma once
#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"
#include "driver/uart.h"

typedef struct {
    int uart_num;          // si <0, toma CONFIG_RS485_UART_NUM
    int tx_io;             // si <0, CONFIG_RS485_TX_PIN
    int rx_io;             // si <0, CONFIG_RS485_RX_PIN
    int rts_io;            // si <0 y se usa RTS como DE, CONFIG_RS485_RTS_PIN
    int baudrate;          // si <=0, CONFIG_RS485_BAUD
    uart_parity_t parity;  // por defecto a partir de CONFIG_RS485_PARITY
    uart_stop_bits_t stop_bits; // idem STOP bits
    uint32_t timeout_ms;   // si 0, CONFIG_MODBUS_DEFAULT_TIMEOUT_MS
    uint8_t retries;       // si 0, CONFIG_MODBUS_DEFAULT_RETRIES
    bool use_rs485_hw;     // si true, UART_MODE_RS485_HALF_DUPLEX + RTS como DE
} modbus_rtu_cfg_t;

typedef struct {
    modbus_rtu_cfg_t cfg;
    // internos: mutex, cola si luego agregas async, etc.
} modbus_rtu_master_t;

esp_err_t modbus_rtu_init(modbus_rtu_master_t *ctx, const modbus_rtu_cfg_t *cfg);
esp_err_t modbus_rtu_deinit(modbus_rtu_master_t *ctx);

// Funciones sincrónicas básicas
esp_err_t modbus_read_holding_regs(modbus_rtu_master_t *ctx, uint8_t id,
                                   uint16_t addr, uint16_t qty, uint16_t *out);
esp_err_t modbus_write_single_reg(modbus_rtu_master_t *ctx, uint8_t id,
                                  uint16_t addr, uint16_t value);
esp_err_t modbus_write_multiple_regs(modbus_rtu_master_t *ctx, uint8_t id,
                                     uint16_t addr, uint16_t qty, const uint16_t *values);


// Envia un frame RTU dummy: [ID=1][0x06][Addr=0x1234][Value=0xABCD][CRC]
// Sirve para ver el pulso RS-485 en el bus con osciloscopio.
esp_err_t modbus_send_dummy(modbus_rtu_master_t *ctx, uint8_t slave_id);
