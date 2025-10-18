#include "vdf/vdf_priv.h"   // trae vdf_config_t y vdf_ops_t
#include "modbus_rtu.h"
#include <stdlib.h>
#include <math.h>
#include "esp_log.h"
#include "esp_check.h"   // para ESP_RETURN_ON_ERROR


// 8N1 ≈ 10 bits/byte (+4 bytes de margen)
static inline uint32_t calc_tx_wait_ms(size_t nbytes, uint32_t baud)
{
    uint32_t bits = (uint32_t)(nbytes + 4) * 10;
    uint32_t ms = (bits * 1000U + baud - 1) / baud; // ceil
    if (ms < 20)  ms = 20;
    if (ms > 500) ms = 500;
    return ms;
}


typedef struct {
    modbus_rtu_master_t *mb;
    uint8_t id;
    float fmax_hz;
} cfm50_ctx_t;

#define CFM50_CMD_REG    0x2000
#define CFM50_FREQ_SET   0x1000   // 0..10000 => 0..100.00%
#define CFM50_RUNSTATE   0x3000
#define CFM50_FREQ_READ  0x7000   // 0.01 Hz
#define CFM50_FAULT_CODE 0x8000

static esp_err_t cfm50_init(void **impl, const vdf_config_t *cfg)
{
    if (!impl || !cfg || !cfg->mb) return ESP_ERR_INVALID_ARG;
    cfm50_ctx_t *c = calloc(1, sizeof(*c));
    if (!c) return ESP_ERR_NO_MEM;
    c->mb = cfg->mb;
    c->id = cfg->slave_id;
    c->fmax_hz = (cfg->fmax_hz > 0) ? cfg->fmax_hz : 50.0f; // o 100.0f según P0-10
    *impl = c;
    return ESP_OK;
}
static void cfm50_deinit(void *impl){ free(impl); }

static esp_err_t cfm50_run_fwd(void *impl){ cfm50_ctx_t *c=(cfm50_ctx_t*)impl; return modbus_write_single_reg(c->mb, c->id, CFM50_CMD_REG, 0x0001); }
static esp_err_t cfm50_run_rev(void *impl){ cfm50_ctx_t *c=(cfm50_ctx_t*)impl; return modbus_write_single_reg(c->mb, c->id, CFM50_CMD_REG, 0x0002); }
static esp_err_t cfm50_stop   (void *impl){ cfm50_ctx_t *c=(cfm50_ctx_t*)impl; return modbus_write_single_reg(c->mb, c->id, CFM50_CMD_REG, 0x0006); }
static esp_err_t cfm50_reset  (void *impl){ cfm50_ctx_t *c=(cfm50_ctx_t*)impl; return modbus_write_single_reg(c->mb, c->id, CFM50_CMD_REG, 0x0007); }

static esp_err_t cfm50_set_hz(void *impl, float hz)
{
    cfm50_ctx_t *c=(cfm50_ctx_t*)impl;
    if (hz < 0)         hz = 0;
    if (hz > c->fmax_hz) hz = c->fmax_hz;
    int val = lroundf((hz / (c->fmax_hz>0?c->fmax_hz:50.0f)) * 10000.0f);
    if (val < 0) val = 0;
    if (val > 10000) val = 10000;
    return modbus_write_single_reg(c->mb, c->id, CFM50_FREQ_SET, (uint16_t)val);
}

static esp_err_t cfm50_get_hz(void *impl, float *out_hz)
{
    if (!out_hz) return ESP_ERR_INVALID_ARG;
    cfm50_ctx_t *c=(cfm50_ctx_t*)impl;
    uint16_t raw=0;
    esp_err_t e = modbus_read_holding_regs(c->mb, c->id, CFM50_FREQ_READ, 1, &raw);
    if (e != ESP_OK) return e;
    *out_hz = raw * 0.01f;
    return ESP_OK;
}

static esp_err_t cfm50_get_status(void *impl, uint16_t *out)
{
    if (!out) return ESP_ERR_INVALID_ARG;
    cfm50_ctx_t *c=(cfm50_ctx_t*)impl;
    return modbus_read_holding_regs(c->mb, c->id, CFM50_RUNSTATE, 1, out);
}

static esp_err_t cfm50_get_fault(void *impl, uint16_t *out)
{
    if (!out) return ESP_ERR_INVALID_ARG;
    cfm50_ctx_t *c=(cfm50_ctx_t*)impl;
    return modbus_read_holding_regs(c->mb, c->id, CFM50_FAULT_CODE, 1, out);
}

const vdf_ops_t VDF_OPS_CFM50 = {
    .init = cfm50_init, .deinit = cfm50_deinit,
    .run_fwd = cfm50_run_fwd, .run_rev = cfm50_run_rev,
    .stop = cfm50_stop, .reset = cfm50_reset,
    .set_hz = cfm50_set_hz, .get_hz = cfm50_get_hz,
    .get_status = cfm50_get_status, .get_fault = cfm50_get_fault,
};

/* ... todo tu código arriba ... */

static const vdf_ops_t OPS_CFM50 = {
    .init = cfm50_init, .deinit = cfm50_deinit,
    .run_fwd = cfm50_run_fwd, .run_rev = cfm50_run_rev,
    .stop = cfm50_stop, .reset = cfm50_reset,
    .set_hz = cfm50_set_hz, .get_hz = cfm50_get_hz,
    .get_status = cfm50_get_status, .get_fault = cfm50_get_fault,
};

const vdf_ops_t* vdf_ops_cfm50(void) {
    return &OPS_CFM50;
}
