#include "vdf/vdf_priv.h"
#include <stdlib.h>

typedef struct vdf_handle_s {
    vdf_ops_t ops;
    void *impl;
} vdf_handle_s;

static const vdf_ops_t* pick_ops(vdf_model_t m) {
    switch (m) {
        case VDF_MODEL_CFM50: return vdf_ops_cfm50();
        case VDF_MODEL_IG5A:  return vdf_ops_ig5a();
        default:              return NULL;
    }
}


// resto igual…

esp_err_t vdf_init(const vdf_config_t *cfg, vdf_handle_t *out)
{
    if (!cfg || !out) return ESP_ERR_INVALID_ARG;
    const vdf_ops_t *ops = pick_ops(cfg->model);
    if (!ops) return ESP_ERR_NOT_SUPPORTED;

    vdf_handle_s *h = calloc(1, sizeof(*h));
    if (!h) return ESP_ERR_NO_MEM;
    h->ops = *ops;

    esp_err_t e = h->ops.init(&h->impl, cfg);
    if (e != ESP_OK) { free(h); return e; }

    *out = h;
    return ESP_OK;
}

/* resto igual (CALL macros y wrappers) */

void vdf_deinit(vdf_handle_t _h)
{
    if (!_h) return;
    vdf_handle_s *h = (vdf_handle_s*)_h;
    if (h->ops.deinit) h->ops.deinit(h->impl);
    free(h);
}

#define CALL(OP, ...) do { \
    vdf_handle_s *h = (vdf_handle_s*)_h; \
    if (!h || !h->ops.OP) return ESP_ERR_INVALID_STATE; \
    return h->ops.OP(h->impl, ##__VA_ARGS__); \
} while(0)

esp_err_t vdf_run_forward(vdf_handle_t _h)                { CALL(run_fwd); }
esp_err_t vdf_run_reverse(vdf_handle_t _h)                { CALL(run_rev); }
esp_err_t vdf_stop(vdf_handle_t _h)                       { CALL(stop); }
esp_err_t vdf_reset_fault(vdf_handle_t _h)                { CALL(reset); }
esp_err_t vdf_set_freq_hz(vdf_handle_t _h, float hz)      { CALL(set_hz, hz); }
esp_err_t vdf_get_freq_hz(vdf_handle_t _h, float *out_hz) { CALL(get_hz, out_hz); }
esp_err_t vdf_get_status_raw(vdf_handle_t _h, uint16_t *o){ CALL(get_status, o); }
esp_err_t vdf_get_fault_raw(vdf_handle_t _h, uint16_t *o) { CALL(get_fault, o); }
