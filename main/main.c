#include "modbus_rtu.h"
#include "vfd_cfm50.h"
#include "esp_log.h"

void app_main(void)
{
    modbus_rtu_master_t mb;

    /*modbus_rtu_cfg_t cfg = {
        .uart_num = -1, .tx_io = -1, .rx_io = -1, .rts_io = -1,
        .baudrate = -1, .parity = UART_PARITY_DISABLE, .stop_bits = UART_STOP_BITS_1,
        .timeout_ms = 200, .retries = 0, .use_rs485_hw = true
    };*/

    modbus_rtu_cfg_t cfg = {
    .uart_num  = 1,              // suele ser UART1 en Kincony
    .tx_io     = 13,             // <-- tu TX (DI del MAX13487)
    .rx_io     = 16,             // <-- tu RX (RO del MAX13487)
    .rts_io    = -1,             // no usamos RTS/DE
    .baudrate  = 9600,
    .parity    = UART_PARITY_DISABLE,
    .stop_bits = UART_STOP_BITS_1,
    .timeout_ms= 200,
    .retries   = 0,
    .use_rs485_hw = false        // <-- clave: modo UART normal
};

    ESP_ERROR_CHECK(modbus_rtu_init(&mb, &cfg));

    vTaskDelay(pdMS_TO_TICKS(200));

    // Enviar dos ráfagas separadas para que sea fácil de ver
    ESP_ERROR_CHECK(modbus_send_dummy(&mb, /*slave_id*/ 1));
    vTaskDelay(pdMS_TO_TICKS(100));
    ESP_ERROR_CHECK(modbus_send_dummy(&mb, /*slave_id*/ 1));

    ESP_LOGI("APP", "Dummy frames enviados.");

    //vfd_cfm50_t vfd;
    //ESP_ERROR_CHECK(vfd_cfm50_init(&vfd, &mb, /*slave*/ 1));

    // Ejemplo (completaremos las funciones en vfd_cfm50.c)
    // ESP_ERROR_CHECK(vfd_cfm50_set_freq_hz(&vfd, 10.0f));
    // ESP_ERROR_CHECK(vfd_cfm50_run(&vfd));
}
