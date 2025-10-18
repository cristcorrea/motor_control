#pragma once
#include "vdf/vdf.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    esp_err_t (*init)(void **impl, const vdf_config_t *cfg);
    void      (*deinit)(void *impl);
    esp_err_t (*run_fwd)(void *impl);
    esp_err_t (*run_rev)(void *impl);
    esp_err_t (*stop)(void *impl);
    esp_err_t (*reset)(void *impl);
    esp_err_t (*set_hz)(void *impl, float hz);
    esp_err_t (*get_hz)(void *impl, float *out_hz);
    esp_err_t (*get_status)(void *impl, uint16_t *out);
    esp_err_t (*get_fault)(void *impl, uint16_t *out);
} vdf_ops_t;

// Getters de backend (¡sin __attribute__((weak))!)
const vdf_ops_t* vdf_ops_cfm50(void);
const vdf_ops_t* vdf_ops_ig5a(void);

#ifdef __cplusplus
}
#endif
