#include "boot_port.h"
#include "stm32f4xx.h"
#include "ota_handoff.h"

#ifndef AMR_OTA_ALLOW_UNSIGNED_LAB
#define AMR_OTA_ALLOW_UNSIGNED_LAB 0
#endif

/* SWD-visible diagnostics, not a network/control endpoint. */
volatile amr_ota_boot_result_t amr_boot_diagnostic;
volatile uint32_t amr_boot_build_id, amr_boot_unsigned_lab;
const uint32_t amr_boot_policy_marker = AMR_OTA_ALLOW_UNSIGNED_LAB ? UINT32_C(0x4C414232) : UINT32_C(0x44454E59);
/* No CRT0/stdio. Keep newlib's constructor walker with an empty board hook. */
void _init(void);
void _init(void) {}

int main(void)
{
    amr_ota_nor_t nor; amr_ota_boot_io_t io;
    uint8_t handoff_bytes[64],request_bytes[32];
    amr_ota_handoff_t previous;amr_ota_confirm_request_t request;
    amr_ota_port_read_handoff(handoff_bytes);amr_ota_port_read_request(request_bytes);
    amr_ota_port_clear_request(); /* Consume before any IO or persistent update. */
    bool previous_valid=amr_ota_handoff_decode(handoff_bytes,&previous);
    bool request_valid=amr_ota_request_decode(request_bytes,&request);
    uint32_t cause=RCC->CSR;
    bool software=(cause&RCC_CSR_SFTRSTF)!=0 &&
        (cause&(RCC_CSR_PORRSTF|RCC_CSR_BORRSTF|RCC_CSR_IWDGRSTF|RCC_CSR_WWDGRSTF|RCC_CSR_LPWRRSTF))==0;
    amr_boot_build_id = AMR_BOOT_BUILD_ID;
    amr_boot_unsigned_lab = AMR_OTA_ALLOW_UNSIGNED_LAB;
    amr_boot_diagnostic.action = AMR_OTA_MAINTENANCE;
    amr_boot_diagnostic.error = AMR_OTA_IO_ERROR;
    if (amr_boot_port_init(&nor, &io)) {
        amr_ota_metadata_t initial;unsigned slot;
        amr_ota_rc_t rc=amr_ota_metadata_load(&io.nor,&initial,&slot);
        if(rc!=AMR_OTA_OK){amr_boot_diagnostic.error=rc;goto maintenance;}
        bool confirmed_now=false;
        if(previous_valid&&request_valid){
            rc=amr_ota_boot_accept_request(&io,&previous,&request,software,AMR_OTA_ALLOW_UNSIGNED_LAB!=0);
            confirmed_now=rc==AMR_OTA_OK;
            if(rc==AMR_OTA_IO_ERROR){amr_boot_diagnostic.error=rc;goto maintenance;}
        }
        amr_boot_diagnostic = amr_ota_boot_run(&io, AMR_OTA_ALLOW_UNSIGNED_LAB != 0);
        if (amr_boot_diagnostic.action == AMR_OTA_BOOT_ACTIVE ||
            amr_boot_diagnostic.action == AMR_OTA_BOOT_TRIAL){
            amr_ota_metadata_t current;
            rc=amr_ota_metadata_load(&io.nor,&current,&slot);
            if(rc!=AMR_OTA_OK){amr_boot_diagnostic.error=rc;goto maintenance;}
            bool trial=amr_boot_diagnostic.action==AMR_OTA_BOOT_TRIAL;
            amr_ota_handoff_t next={
                trial?AMR_OTA_HANDOFF_TRIAL:confirmed_now?AMR_OTA_HANDOFF_JUST_CONFIRMED:
                initial.state!=AMR_OTA_CONFIRMED?AMR_OTA_HANDOFF_RECOVERED:AMR_OTA_HANDOFF_CONFIRMED,
                previous_valid?previous.epoch+1u:1u,current.generation,
                trial?current.candidate:current.active,AMR_BOOT_BUILD_ID,false};
            if(!amr_ota_handoff_encode(&next,handoff_bytes)){amr_boot_diagnostic.error=AMR_OTA_INVALID;goto maintenance;}
            amr_ota_port_write_handoff(handoff_bytes);amr_boot_jump();
        }
    }
maintenance:
    for (;;) { amr_boot_feed(NULL); __NOP(); } /* Maintenance: SWD recovery only. */
}
