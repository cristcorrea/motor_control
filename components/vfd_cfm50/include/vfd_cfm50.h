#pragma once
#include "esp_err.h"
#include "modbus_rtu.h"
#include <stdbool.h>

typedef struct {
    modbus_rtu_master_t *mb;
    uint8_t slave_id;
    float base_freq_hz;      // 50/60
    float lsb_hz;            // resolución del setpoint (ej: 0.01 Hz por LSB)
} vfd_cfm50_t;

esp_err_t vfd_cfm50_init(vfd_cfm50_t *vfd, modbus_rtu_master_t *mb, uint8_t slave_id);

// Control
esp_err_t vfd_cfm50_set_freq_hz(vfd_cfm50_t *vfd, float hz);
esp_err_t vfd_cfm50_run(vfd_cfm50_t *vfd);
esp_err_t vfd_cfm50_stop(vfd_cfm50_t *vfd);
esp_err_t vfd_cfm50_set_direction(vfd_cfm50_t *vfd, bool forward);

// Lecturas
esp_err_t vfd_cfm50_read_freq_hz(vfd_cfm50_t *vfd, float *out_hz);
esp_err_t vfd_cfm50_read_status(vfd_cfm50_t *vfd, uint16_t *out_status);
esp_err_t vfd_cfm50_read_fault(vfd_cfm50_t *vfd, uint16_t *out_fault_code);
esp_err_t vfd_cfm50_reset_fault(vfd_cfm50_t *vfd);
