#include "ota_storage_board.h"
#include "ota_boot.h"
#include "ota_trial_board.h"
#include "ota_handoff.h"
#include <string.h>
#if !AMR_OTA_APP || (!AMR_OTA_MIGRATION_READONLY && !AMR_OTA_QUERY_INTEGRATION) || !AMR_OTA_TCP_RESOURCES
#error "Storage requires explicit inhibited maintenance or normal QUERY profile"
#endif
const uint32_t amr_ota_storage_marker=UINT32_C(0x53544F52);

static bool owns(amr_ota_storage_t *s)
{
    return !__get_IPSR() && s->owner && s->owner==xTaskGetCurrentTaskHandle();
}
static bool readonly_gate(void *context)
{
    amr_ota_storage_t *s=context;
    return !__get_IPSR() && (AMR_OTA_QUERY_INTEGRATION || amr_ota_app_readonly()) &&
        amr_ota_app_phase==AMR_TRIAL_CONFIRMED && s->safety_gate(s->gate_context);
}
static bool take(void *context)
{
    amr_ota_storage_t *s=context;
    if (__get_IPSR() || !xTaskGetCurrentTaskHandle() || xSemaphoreTake(s->mutex,0)!=pdTRUE) return false;
    s->owner=xTaskGetCurrentTaskHandle();return true;
}
static void release(void *context)
{
    amr_ota_storage_t *s=context;
    if (!owns(s)) return;
    if(s->initialized) HAL_GPIO_WritePin(GPIOD,GPIO_PIN_3,GPIO_PIN_SET);
    s->verified=false;s->owner=NULL;
    (void)xSemaphoreGive(s->mutex);
}
static uintptr_t owner_id(void *context)
{(void)context;return __get_IPSR()?0:(uintptr_t)xTaskGetCurrentTaskHandle();}
static uint32_t millis(void *context){(void)context;return HAL_GetTick();}
static void cooperate(void *context)
{(void)context;taskYIELD(); /* Never feed the hardware watchdog from storage. */}
static void select_spi(void *context,bool active)
{
    amr_ota_storage_t *s=context;
    if (!owns(s)) return;
    HAL_GPIO_WritePin(GPIOD,GPIO_PIN_3,active?GPIO_PIN_RESET:GPIO_PIN_SET);
    /* Delay only with CS released. In particular, busy polling yields CPU. */
    if(!active) vTaskDelay(1);
}
static bool spi_byte(void *context,uint8_t tx,uint8_t *rx)
{
    amr_ota_storage_t *s=context;
    return owns(s) && readonly_gate(s) && HAL_SPI_TransmitReceive(&s->spi,&tx,rx,1,20)==HAL_OK;
}
static bool read_nor(void *c,uint32_t a,uint8_t *p,size_t n)
{amr_ota_storage_t *s=c;return owns(s)&&readonly_gate(s)&&amr_ota_nor_read(&s->nor,a,p,n);}
static bool erase_nor(void *c,uint32_t a)
{
#if AMR_OTA_QUERY_INTEGRATION
    (void)c;(void)a;return false;
#else
    amr_ota_storage_t *s=c;return owns(s)&&readonly_gate(s)&&s->verified&&amr_ota_nor_erase(&s->nor,a);
#endif
}
static bool write_nor(void *c,uint32_t a,const uint8_t *p,size_t n)
{
#if AMR_OTA_QUERY_INTEGRATION
    (void)c;(void)a;(void)p;(void)n;return false;
#else
    amr_ota_storage_t *s=c;return owns(s)&&readonly_gate(s)&&s->verified&&amr_ota_nor_program(&s->nor,a,p,n);
#endif
}
static bool snapshot(void *c,amr_ota_metadata_t *m)
{
    amr_ota_storage_t *s=c;unsigned slot;
    amr_ota_io_t io={s,read_nor,erase_nor,write_nor};
    return owns(s)&&amr_ota_metadata_load(&io,m,&slot)==AMR_OTA_OK;
}
static bool same(const amr_ota_image_t *a,const amr_ota_image_t *b)
{return a->size==b->size&&a->crc32==b->crc32&&a->version==b->version&&
    a->interface_version==b->interface_version&&a->load_address==b->load_address;}
static bool permitted(void *c)
{
    amr_ota_storage_t *s=c;amr_ota_metadata_t m;
    return owns(s)&&readonly_gate(s)&&s->verified&&snapshot(s,&m)&&
        m.state==AMR_OTA_CONFIRMED&&same(&s->active,&m.active);
}
static bool read_app(void *c,uint32_t a,uint8_t *p,size_t n)
{
    amr_ota_storage_t *s=c;
    if(!owns(s)||!p||!n||n>256||!amr_ota_range_contains(AMR_OTA_APP_BASE,AMR_OTA_APP_SIZE,a,(uint32_t)n))return false;
    memcpy(p,(const void *)(uintptr_t)a,n);return true;
}
#if !AMR_OTA_QUERY_INTEGRATION
static bool no_erase(void *c){(void)c;return false;}
static bool no_program(void *c,uint32_t a,const uint8_t *p,size_t n)
{(void)c;(void)a;(void)p;(void)n;return false;}
#endif
static amr_ota_rc_t stage(void *c)
{
#if AMR_OTA_QUERY_INTEGRATION
    (void)c;return AMR_OTA_INVALID;
#else
    amr_ota_storage_t *s=c;
    if(!permitted(s))return AMR_OTA_INVALID;
    amr_ota_boot_io_t io={{s,read_nor,erase_nor,write_nor},s,read_app,no_erase,no_program,cooperate};
    return amr_ota_boot_stage(&io,s->lab);
#endif
}
static bool prepare(void *c)
{
    amr_ota_storage_t *s=c;s->verified=false;
    if(!owns(s)||!readonly_gate(s))return false;
    if(!s->initialized){
        __HAL_RCC_GPIOA_CLK_ENABLE();__HAL_RCC_GPIOB_CLK_ENABLE();__HAL_RCC_GPIOD_CLK_ENABLE();
        __HAL_RCC_SPI1_CLK_ENABLE();
        HAL_GPIO_WritePin(GPIOD,GPIO_PIN_3,GPIO_PIN_SET);
        GPIO_InitTypeDef g={0};g.Pin=GPIO_PIN_3;g.Mode=GPIO_MODE_OUTPUT_PP;
        g.Pull=GPIO_NOPULL;g.Speed=GPIO_SPEED_FREQ_LOW;HAL_GPIO_Init(GPIOD,&g);
        g.Pin=GPIO_PIN_5;g.Mode=GPIO_MODE_AF_PP;g.Alternate=GPIO_AF5_SPI1;HAL_GPIO_Init(GPIOA,&g);
        g.Pin=GPIO_PIN_4|GPIO_PIN_5;HAL_GPIO_Init(GPIOB,&g);
        s->spi.Instance=SPI1;s->spi.Init.Mode=SPI_MODE_MASTER;s->spi.Init.Direction=SPI_DIRECTION_2LINES;
        s->spi.Init.DataSize=SPI_DATASIZE_8BIT;s->spi.Init.CLKPolarity=SPI_POLARITY_LOW;
        s->spi.Init.CLKPhase=SPI_PHASE_1EDGE;s->spi.Init.NSS=SPI_NSS_SOFT;
        s->spi.Init.BaudRatePrescaler=SPI_BAUDRATEPRESCALER_256;
        s->spi.Init.FirstBit=SPI_FIRSTBIT_MSB;s->spi.Init.TIMode=SPI_TIMODE_DISABLE;
        s->spi.Init.CRCCalculation=SPI_CRCCALCULATION_DISABLE;s->spi.Init.CRCPolynomial=7;
        if(HAL_SPI_Init(&s->spi)!=HAL_OK)return false;
        s->initialized=true;
    }
    amr_ota_spi_t spi={s,select_spi,spi_byte,millis,cooperate};
    if(!amr_ota_nor_init(&s->nor,&spi))return false;
    amr_ota_metadata_t m;amr_ota_handoff_t h;uint8_t bytes[256];
    amr_ota_port_read_handoff(bytes);
    if(!amr_ota_handoff_decode(bytes,&h)||!h.application_entered||h.kind==AMR_OTA_HANDOFF_TRIAL||
       !snapshot(s,&m)||(m.state!=AMR_OTA_CONFIRMED&&m.state!=AMR_OTA_STAGED)||
       !same(&h.image,&m.active)||!amr_ota_image_valid(&m.active))return false;
    uint32_t crc=UINT32_MAX;
    for(uint32_t off=0;off<m.active.size;){
        size_t n=m.active.size-off;if(n>256)n=256;
        if(!readonly_gate(s)||!read_app(s,AMR_OTA_APP_BASE+off,bytes,n)||
           (!off&&!amr_ota_vectors_valid(&m.active,bytes)))return false;
        crc=amr_ota_crc32_update(crc,bytes,n);off+=(uint32_t)n;vTaskDelay(1);
    }
    if((crc^UINT32_MAX)!=m.active.crc32)return false;
    s->active=m.active;s->verified=true;return true;
}
bool amr_ota_storage_create(amr_ota_storage_t *s,bool (*gate)(void *),void *ctx,
    bool lab,uint32_t idle,uint32_t lease,amr_ota_worker_io_t *out)
{
    if(!s||!gate||!out||__get_IPSR()||!idle||idle>=0x80000000u||!lease||lease>=0x80000000u)return false;
    memset(s,0,sizeof *s);s->safety_gate=gate;s->gate_context=ctx;s->lab=lab && !AMR_OTA_QUERY_INTEGRATION;
    s->mutex=xSemaphoreCreateMutexStatic(&s->mutex_storage);if(!s->mutex)return false;
    memset(out,0,sizeof *out);out->context=s;out->try_lock=take;out->unlock=release;
    out->owner_id=owner_id;out->readonly_allowed=readonly_gate;out->prepare=prepare;
    out->download=(amr_ota_download_io_t){{s,read_nor,erase_nor,write_nor},s,permitted,millis,stage};
    /* Explicit reset remains unbound until bounded TCP TX completion is designed. */
    out->protocol=(amr_ota_protocol_io_t){s,snapshot,NULL,NULL,5000,AMR_OTA_QUERY_INTEGRATION!=0};
    out->idle_timeout_ms=idle;out->lease_timeout_ms=lease;out->unsigned_lab=s->lab;return true;
}
