#include "../../app/ota_cooperate_policy.h"
#include <stdio.h>
#include <stdlib.h>
#define CHECK(x) do{if(!(x)){fprintf(stderr,"policy failure line %d\n",__LINE__);abort();}}while(0)
int main(void)
{
    ota_cooperate_policy_t p;ota_cooperate_init(&p,100);
    unsigned yields=0;
    for(unsigned i=1;i<=4096;i++){
        bool yes=ota_cooperate_byte(&p);yields+=yes;
        CHECK(yes==(i%16u==0u));
    }
    CHECK(yields==256 && p.bytes==0);
    for(uint32_t ms=100;ms<105;ms++)CHECK(!ota_cooperate_delay(&p,ms));
    CHECK(ota_cooperate_delay(&p,105));CHECK(!ota_cooperate_delay(&p,105));
    CHECK(!ota_cooperate_delay(&p,109));CHECK(ota_cooperate_delay(&p,110));
    /* Long inactive periods do not accumulate a burst of delays. */
    CHECK(ota_cooperate_delay(&p,10000));CHECK(!ota_cooperate_delay(&p,10000));
    ota_cooperate_init(&p,UINT32_MAX-2u);
    CHECK(!ota_cooperate_delay(&p,UINT32_MAX));CHECK(!ota_cooperate_delay(&p,1));
    CHECK(ota_cooperate_delay(&p,2));CHECK(!ota_cooperate_delay(&p,3));
    ota_cooperate_init(&p,7);CHECK(p.bytes==0 && p.last_delay_ms==7);
    puts("ota_cooperate: bounded yield quantum, delay budget, idle and wrap passed");
    return 0;
}
