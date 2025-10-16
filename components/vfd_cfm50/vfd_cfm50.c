#include "vfd_cfm50.h"
#include "esp_err.h"

esp_err_t vfd_cfm50_init(vfd_cfm50_t *vfd, modbus_rtu_master_t *mb, uint8_t slave_id)
{
    if (!vfd || !mb) return ESP_ERR_INVALID_ARG;
    vfd->mb = mb;
    vfd->slave_id = slave_id;
    vfd->base_freq_hz = 50.0f;
    vfd->lsb_hz = 0.01f;
    return ESP_OK;
}
esp_err_t vfd_cfm50_set_freq_hz(vfd_cfm50_t *vfd, float hz) { (void)vfd; (void)hz; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t vfd_cfm50_run(vfd_cfm50_t *vfd)                   { (void)vfd;          return ESP_ERR_NOT_SUPPORTED; }
esp_err_t vfd_cfm50_stop(vfd_cfm50_t *vfd)                  { (void)vfd;          return ESP_ERR_NOT_SUPPORTED; }
esp_err_t vfd_cfm50_set_direction(vfd_cfm50_t *vfd, bool f) { (void)vfd; (void)f; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t vfd_cfm50_read_freq_hz(vfd_cfm50_t *vfd, float *o){ (void)vfd; (void)o; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t vfd_cfm50_read_status(vfd_cfm50_t *vfd, uint16_t *o){(void)vfd;(void)o; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t vfd_cfm50_read_fault(vfd_cfm50_t *vfd, uint16_t *o){ (void)vfd;(void)o; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t vfd_cfm50_reset_fault(vfd_cfm50_t *vfd)           { (void)vfd;          return ESP_ERR_NOT_SUPPORTED; }
