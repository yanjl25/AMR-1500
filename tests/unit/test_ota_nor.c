#include "ota_nor.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do { if(!(x)){fprintf(stderr,"%d: %s\n",__LINE__,#x);exit(1);} } while(0)
typedef struct {
    uint8_t data[0x200000],op,sr1,sr2,sr3,id[3];
    unsigned index,address,used,busy,calls,fail_at,transactions;
    uint32_t now;bool selected,wel,missing_wel,stuck,corrupt_program,corrupt_erase;
} chip_t;
static chip_t chip;
static size_t pos(unsigned address){CHECK(address>=AMR_OTA_META_A&&address<AMR_OTA_END);return address-AMR_OTA_META_A;}
static void select_spi(void *p,bool active)
{
    chip_t *c=p;
    if(active){CHECK(!c->selected);c->selected=true;c->index=0;c->used=0;c->address=0;c->op=0;return;}
    if(c->selected){
        if(c->op==6)c->wel=!c->missing_wel;
        if(c->op==2&&c->used){CHECK(c->wel);c->wel=false;c->busy=3;if(c->corrupt_program)c->data[pos(c->address)]^=1;}
        if(c->op==0x20&&c->index==4){CHECK(c->wel);c->wel=false;c->busy=4;CHECK(!(c->address&4095));
            memset(c->data+pos(c->address),0xFF,4096);if(c->corrupt_erase)c->data[pos(c->address)]=0;}
    }
    c->selected=false;
}
static bool byte_spi(void *p,uint8_t tx,uint8_t *rx)
{
    chip_t *c=p;CHECK(c->selected);if(++c->calls==c->fail_at)return false;
    *rx=0xFF;
    if(c->index==0){c->op=tx;c->transactions++;CHECK(tx==3||tx==5||tx==6||tx==2||tx==0x20||tx==0x35||tx==0x15||tx==0x9F);}
    else if(c->op==3||c->op==2||c->op==0x20){
        if(c->index<=3)c->address=(c->address<<8)|tx;
        else if(c->op==3)*rx=c->data[pos(c->address+c->used++)];
        else if(c->op==2){CHECK(c->wel&&(c->address&255u)+c->used<256);c->data[pos(c->address+c->used++)]&=tx;}
    }else if(c->op==5){*rx=c->sr1|(c->wel?2u:0u)|((c->stuck||c->busy)?1u:0u);if(c->busy)c->busy--;}
    else if(c->op==0x35)*rx=c->sr2;
    else if(c->op==0x15)*rx=c->sr3;
    else if(c->op==0x9F){CHECK(c->index<=3);*rx=c->id[c->index-1];}
    c->index++;return true;
}
static uint32_t now(void *p){return ((chip_t *)p)->now++;}
static void feed(void *p){(void)p;}
static void prepare(amr_ota_nor_t *n)
{
    memset(&chip,0,sizeof chip);memset(chip.data,0xFF,sizeof chip.data);
    chip.id[0]=0xEF;chip.id[1]=0x40;chip.id[2]=0x18;chip.sr2=2;chip.sr3=0x60;
    amr_ota_spi_t spi={&chip,select_spi,byte_spi,now,feed};CHECK(amr_ota_nor_init(n,&spi));chip.calls=0;
}
int main(void)
{
    amr_ota_nor_t n;uint8_t data[256],out[256];memset(data,0x55,sizeof data);prepare(&n);
    CHECK(amr_ota_nor_program(&n,AMR_OTA_CANDIDATE,data,256));
    CHECK(amr_ota_nor_read(&n,AMR_OTA_CANDIDATE,out,256)&&!memcmp(data,out,256));
    memset(data,0xFF,sizeof data);CHECK(!amr_ota_nor_program(&n,AMR_OTA_CANDIDATE,data,256));
    CHECK(amr_ota_nor_erase(&n,AMR_OTA_CANDIDATE));
    CHECK(chip.data[pos(AMR_OTA_CANDIDATE)]==0xFF);
    unsigned tx=chip.transactions;
    CHECK(!amr_ota_nor_read(&n,AMR_OTA_META_A-1,out,1));
    CHECK(!amr_ota_nor_read(&n,AMR_OTA_END-1,out,2));
    CHECK(!amr_ota_nor_read(&n,AMR_OTA_META_A,out,257));
    CHECK(!amr_ota_nor_program(&n,AMR_OTA_META_A+255,data,2));
    CHECK(!amr_ota_nor_program(&n,AMR_OTA_META_A,data,0));
    CHECK(!amr_ota_nor_erase(&n,AMR_OTA_META_A+1));CHECK(!amr_ota_nor_erase(&n,AMR_OTA_END));
    CHECK(tx==chip.transactions);
    prepare(&n);chip.sr1=4;CHECK(!amr_ota_nor_erase(&n,AMR_OTA_META_A)&&!n.ready);
    prepare(&n);chip.sr2|=0x40;CHECK(!amr_ota_nor_program(&n,AMR_OTA_META_A,data,16));
    prepare(&n);chip.sr3|=4;CHECK(!amr_ota_nor_erase(&n,AMR_OTA_META_A));
    prepare(&n);chip.missing_wel=true;CHECK(!amr_ota_nor_erase(&n,AMR_OTA_META_A));
    prepare(&n);chip.stuck=true;chip.now=UINT32_MAX-50u;CHECK(!amr_ota_nor_read(&n,AMR_OTA_META_A,out,16));CHECK(!n.ready&&!chip.selected);
    prepare(&n);chip.corrupt_program=true;memset(data,0x55,16);CHECK(!amr_ota_nor_program(&n,AMR_OTA_META_A,data,16));CHECK(!n.ready);
    prepare(&n);chip.corrupt_erase=true;CHECK(!amr_ota_nor_erase(&n,AMR_OTA_META_A));CHECK(!n.ready);
    prepare(&n);CHECK(amr_ota_nor_program(&n,AMR_OTA_META_A,data,16));unsigned calls=chip.calls;
    for(unsigned fail=1;fail<=calls;++fail){prepare(&n);chip.fail_at=fail;
        CHECK(!amr_ota_nor_program(&n,AMR_OTA_META_A,data,16));CHECK(!n.ready&&!chip.selected);
        tx=chip.transactions;CHECK(!amr_ota_nor_read(&n,AMR_OTA_META_A,out,1));CHECK(tx==chip.transactions);}
    prepare(&n);chip.id[2]=0x17;amr_ota_spi_t spi=n.spi;CHECK(!amr_ota_nor_init(&n,&spi));
    printf("NOR protocol: range/page/timeout/protection/readback and %u SPI-byte fault points PASS\n",calls);
    return 0;
}
