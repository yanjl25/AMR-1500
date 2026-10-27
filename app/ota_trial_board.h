#ifndef AMR_OTA_TRIAL_BOARD_H
#define AMR_OTA_TRIAL_BOARD_H
#include "ota_trial.h"
#ifndef AMR_OTA_MIGRATION_READONLY
#define AMR_OTA_MIGRATION_READONLY 0
#endif
void amr_ota_app_early_init(void);
bool amr_ota_app_readonly(void);
bool amr_ota_app_manual_required(void);
void amr_ota_app_observe(uint32_t kernel_ms,const amr_ota_trial_health_t *health);
extern volatile amr_ota_trial_phase_t amr_ota_app_phase;
#endif
