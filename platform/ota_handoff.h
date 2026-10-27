#ifndef AMR_OTA_HANDOFF_PORT_H
#define AMR_OTA_HANDOFF_PORT_H
#include "ota_trial.h"
void amr_ota_port_read_handoff(uint8_t out[64]);
void amr_ota_port_write_handoff(const uint8_t in[64]);
void amr_ota_port_read_request(uint8_t out[32]);
void amr_ota_port_write_request(const uint8_t in[32]);
void amr_ota_port_clear_request(void);
void amr_ota_port_reset(void);
#endif
