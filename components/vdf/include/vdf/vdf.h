#pragma once
#include "esp_err.h"
#include <stdint.h>
#include <stdbool.h>
#include "modbus_rtu.h"   // usa el typedef REAL de tu transporte (evita conflictos)

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    VDF_MODEL_CFM50 = 0,
    VDF_MODEL_IG5A  = 1,
} vdf_model_t;

typedef struct {
    modbus_rtu_master_t *mb;  // transporte RTU ya inicializado
    uint8_t  slave_id;        // dirección Modbus del VDF
    vdf_model_t model;        // backend a usar
    float    fmax_hz;         // para CFM50 (%→Hz). Ej: 50.0 o 100.0
    uint32_t timeout_ms;      // opcional
} vdf_config_t;               // 

typedef struct vdf_handle_s* vdf_handle_t;

esp_err_t vdf_init(const vdf_config_t *cfg, vdf_handle_t *out);
void      vdf_deinit(vdf_handle_t h);

esp_err_t vdf_run_forward(vdf_handle_t h);
esp_err_t vdf_run_reverse(vdf_handle_t h);      // ESP_ERR_NOT_SUPPORTED si no aplica
esp_err_t vdf_stop(vdf_handle_t h);
esp_err_t vdf_reset_fault(vdf_handle_t h);

esp_err_t vdf_set_freq_hz(vdf_handle_t h, float hz);
esp_err_t vdf_get_freq_hz(vdf_handle_t h, float *out_hz);

esp_err_t vdf_get_status_raw(vdf_handle_t h, uint16_t *out_status);
esp_err_t vdf_get_fault_raw(vdf_handle_t h, uint16_t *out_fault);

#ifdef __cplusplus
}
#endif
