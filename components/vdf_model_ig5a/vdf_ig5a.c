#include "vdf/vdf_priv.h"   // trae vdf_config_t y vdf_ops_t
#include "modbus_rtu.h"
#include <stdlib.h>
#include <math.h>

typedef struct {
    modbus_rtu_master_t *mb;
    uint8_t id;
} ig5a_ctx_t;

#define IG5A_CMD_REG   0x0006
#define IG5A_FREQ_SET  0x0005   // 0.01 Hz
#define IG5A_FREQ_READ 0x000A   // 0.01 Hz
#define IG5A_STATUS    0x000E
#define IG5A_FAULT     0x000F

static esp_err_t ig5a_init(void **impl, const vdf_config_t *cfg)
{
    if (!impl || !cfg || !cfg->mb) return ESP_ERR_INVALID_ARG;
    ig5a_ctx_t *c = calloc(1, sizeof(*c));
    if (!c) return ESP_ERR_NO_MEM;
    c->mb = cfg->mb;
    c->id = cfg->slave_id;
    *impl = c;
    return ESP_OK;
}
static void ig5a_deinit(void *impl){ free(impl); }

static esp_err_t ig5a_run_fwd(void *impl){ ig5a_ctx_t *c=(ig5a_ctx_t*)impl; return modbus_write_single_reg(c->mb, c->id, IG5A_CMD_REG, 0x0001); }
static esp_err_t ig5a_run_rev(void *impl){ ig5a_ctx_t *c=(ig5a_ctx_t*)impl; return modbus_write_single_reg(c->mb, c->id, IG5A_CMD_REG, 0x0003); } // RUN+REV
static esp_err_t ig5a_stop   (void *impl){ ig5a_ctx_t *c=(ig5a_ctx_t*)impl; return modbus_write_single_reg(c->mb, c->id, IG5A_CMD_REG, 0x0000); }
static esp_err_t ig5a_reset  (void *impl){ ig5a_ctx_t *c=(ig5a_ctx_t*)impl; return modbus_write_single_reg(c->mb, c->id, IG5A_CMD_REG, 0x0008); }

static esp_err_t ig5a_set_hz(void *impl, float hz)
{
    if (hz < 0)      hz = 0;
    if (hz > 400.0f) hz = 400.0f;
    ig5a_ctx_t *c=(ig5a_ctx_t*)impl;
    uint16_t reg = (uint16_t)lroundf(hz * 100.0f);
    return modbus_write_single_reg(c->mb, c->id, IG5A_FREQ_SET, reg);
}

static esp_err_t ig5a_get_hz(void *impl, float *out_hz)
{
    if (!out_hz) return ESP_ERR_INVALID_ARG;
    ig5a_ctx_t *c=(ig5a_ctx_t*)impl;
    uint16_t raw=0;
    esp_err_t e = modbus_read_holding_regs(c->mb, c->id, IG5A_FREQ_READ, 1, &raw);
    if (e != ESP_OK) return e;
    *out_hz = raw * 0.01f;
    return ESP_OK;
}

static esp_err_t ig5a_get_status(void *impl, uint16_t *out)
{
    if (!out) return ESP_ERR_INVALID_ARG;
    ig5a_ctx_t *c=(ig5a_ctx_t*)impl;
    return modbus_read_holding_regs(c->mb, c->id, IG5A_STATUS, 1, out);
}

static esp_err_t ig5a_get_fault(void *impl, uint16_t *out)
{
    if (!out) return ESP_ERR_INVALID_ARG;
    ig5a_ctx_t *c=(ig5a_ctx_t*)impl;
    return modbus_read_holding_regs(c->mb, c->id, IG5A_FAULT, 1, out);
}

const vdf_ops_t VDF_OPS_IG5A = {
    .init = ig5a_init, .deinit = ig5a_deinit,
    .run_fwd = ig5a_run_fwd, .run_rev = ig5a_run_rev,
    .stop = ig5a_stop, .reset = ig5a_reset,
    .set_hz = ig5a_set_hz, .get_hz = ig5a_get_hz,
    .get_status = ig5a_get_status, .get_fault = ig5a_get_fault,
};


/* ... todo tu código arriba ... */

static const vdf_ops_t OPS_IG5A = {
    .init = ig5a_init, .deinit = ig5a_deinit,
    .run_fwd = ig5a_run_fwd, .run_rev = ig5a_run_rev,
    .stop = ig5a_stop, .reset = ig5a_reset,
    .set_hz = ig5a_set_hz, .get_hz = ig5a_get_hz,
    .get_status = ig5a_get_status, .get_fault = ig5a_get_fault,
};

const vdf_ops_t* vdf_ops_ig5a(void) {
    return &OPS_IG5A;
}
