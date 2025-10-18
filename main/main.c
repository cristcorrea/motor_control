#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include "modbus_rtu.h"   
#include "vdf/vdf.h"     
#include "vdf/vdf_priv.h"
static const char *TAG = "SMOKE_RS485";

// Selecciona el modelo a testear (solo cambia qué frames arma el backend)
#ifndef TEST_MODEL
#define TEST_MODEL VDF_MODEL_CFM50     // o VDF_MODEL_IG5A
#endif


// Fuerza referencias fuertes a los getters para que el linker arrastre los backends
__attribute__((used)) static const void* _vdf_force_link[] = {
    (const void*)vdf_ops_cfm50,
    (const void*)vdf_ops_ig5a,
};


// Config del bus RS485 (tu wiring real: UART1, TX=13, RX=16, sin RTS, 9600-8N1)
static void init_modbus(modbus_rtu_master_t *mb)
{
    modbus_rtu_cfg_t cfg = {
        .uart_num     = 1,
        .tx_io        = 13,                  // DI del transceiver
        .rx_io        = 16,                  // RO del transceiver
        .rts_io       = -1,                  // no usamos RTS
        .baudrate     = 9600,
        .parity       = UART_PARITY_DISABLE,
        .stop_bits    = UART_STOP_BITS_1,
        .timeout_ms   = 200,                 // da igual si no hay slave: habrá timeout
        .retries      = 0,
        .use_rs485_hw = false                // UART normal (auto-direction en el transceiver)
    };
    ESP_ERROR_CHECK(modbus_rtu_init(mb, &cfg));
}

void app_main(void)
{
    // 1) Transporte
    modbus_rtu_master_t mb;
    init_modbus(&mb);

    // 2) VDF unificado (elige CFM50 o IG5A)
    vdf_handle_t vdf;
    vdf_config_t vcfg = {
        .mb        = &mb,
        .slave_id  = 1,                      // ID del futuro VDF (para ahora, da igual)
        .model     = TEST_MODEL,
        .fmax_hz   = 50.0f,                  // CFM50: Hz a 100% (ajusta si usás 100 Hz)
        .timeout_ms= 200,
    };
    ESP_ERROR_CHECK(vdf_init(&vcfg, &vdf));

    ESP_LOGI(TAG, "Enviando frames Modbus RTU cada 1s (sniffer en la PC).");
    ESP_LOGI(TAG, "Nota: como no hay VDF conectado, las llamadas devolverán ESP_ERR_TIMEOUT,");
    ESP_LOGI(TAG, "      pero las TRAMAS igualmente salen por el bus y deberías verlas en la PC.");

    while (1) {
        // --- Secuencia corta de writes/reads para sniffing ---
        // A) Setpoint 10 Hz (CFM50: 0x1000=%*100, IG5A: 0x0005=0.01 Hz)
        esp_err_t e = vdf_set_freq_hz(vdf, 10.0f);
        ESP_LOGI(TAG, "set 10 Hz -> %s", esp_err_to_name(e));
        vTaskDelay(pdMS_TO_TICKS(100));

        // B) RUN forward (CFM50: 0x2000=0x0001, IG5A: 0x0006=0x0001)
        e = vdf_run_forward(vdf);
        ESP_LOGI(TAG, "run fwd   -> %s", esp_err_to_name(e));
        vTaskDelay(pdMS_TO_TICKS(200));

        // C) Cambia a 20 Hz
        e = vdf_set_freq_hz(vdf, 20.0f);
        ESP_LOGI(TAG, "set 20 Hz -> %s", esp_err_to_name(e));
        vTaskDelay(pdMS_TO_TICKS(200));

        // D) (Opcional) lee frecuencia: generará un frame 0x03 (leer holding)
        //    Sin VDF conectado, esperá timeout (es normal en esta prueba)
        float hz = 0;
        e = vdf_get_freq_hz(vdf, &hz);
        ESP_LOGI(TAG, "get Hz    -> %s (%.2f)", esp_err_to_name(e), hz);
        vTaskDelay(pdMS_TO_TICKS(200));

        // E) STOP (CFM50: 0x2000=0x0006 decel, IG5A: 0x0006=0x0000 stop)
        e = vdf_stop(vdf);
        ESP_LOGI(TAG, "stop      -> %s", esp_err_to_name(e));

        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    // (nunca llegamos)
    // vdf_deinit(vdf);
}
