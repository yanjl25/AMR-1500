#include "ota_handoff.h"
#include "stm32f4xx.h"

static void read_words(uint32_t address,uint8_t *out,unsigned words)
{
    volatile const uint32_t *source=(volatile const uint32_t *)(uintptr_t)address;
    for(unsigned i=0;i<words;++i){uint32_t value=source[i];
        for(unsigned j=0;j<4;++j)out[4*i+j]=(uint8_t)(value>>(8*j));}
}
static uint32_t word(const uint8_t *p)
{return (uint32_t)p[0]|(uint32_t)p[1]<<8|(uint32_t)p[2]<<16|(uint32_t)p[3]<<24;}
static void write_words(uint32_t address,const uint8_t *in,unsigned words)
{
    volatile uint32_t *destination=(volatile uint32_t *)(uintptr_t)address;
    destination[0]=0;__DSB();
    for(unsigned i=1;i<words;++i)destination[i]=word(in+4*i);
    __DSB();destination[0]=word(in);__DSB();
}
void amr_ota_port_read_handoff(uint8_t out[64]){read_words(AMR_OTA_HANDOFF_BASE,out,16);}
void amr_ota_port_write_handoff(const uint8_t in[64]){write_words(AMR_OTA_HANDOFF_BASE,in,16);}
void amr_ota_port_read_request(uint8_t out[32]){read_words(AMR_OTA_HANDOFF_BASE+64u,out,8);}
void amr_ota_port_write_request(const uint8_t in[32]){write_words(AMR_OTA_HANDOFF_BASE+64u,in,8);}
void amr_ota_port_clear_request(void)
{*(volatile uint32_t *)(uintptr_t)(AMR_OTA_HANDOFF_BASE+64u)=0;__DSB();}
void amr_ota_port_reset(void){NVIC_SystemReset();}
