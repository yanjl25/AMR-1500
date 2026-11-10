#include "ota_storage_board.h"
#include "ota_boot.h"
#include "ota_trial_board.h"
#include "ota_handoff.h"
#include "critical.h"
#if AMR_OTA_UPLOAD_INTEGRATION
#include "ota_maintenance_board.h"
#endif
#include <string.h>
#if !AMR_OTA_APP || (!AMR_OTA_MIGRATION_READONLY && !AMR_OTA_QUERY_INTEGRATION && !AMR_OTA_UPLOAD_INTEGRATION) || !AMR_OTA_TCP_RESOURCES
#error "Storage requires explicit inhibited maintenance or normal QUERY profile"
#endif
const uint32_t amr_ota_storage_marker=UINT32_C(0x53544F52);
static bool prepare(void *);
static bool snapshot(void *,amr_ota_metadata_t *);
#if AMR_OTA_UPLOAD_INTEGRATION
static GPIO_TypeDef *const ports[4]={GPIOA,GPIOB,GPIOB,GPIOD};
static const uint32_t pins[4]={5,4,5,3};
static void masked(volatile uint32_t *reg,uint32_t mask,uint32_t value)
{*reg=(*reg&~mask)|(value&mask);}
static bool claim_port(amr_ota_storage_t *s)
{
    if(s->port_failed || s->port_saved || (RCC->APB2ENR&RCC_APB2ENR_SPI1EN) ||
       (RCC->AHB1ENR&(RCC_AHB1ENR_GPIOAEN|RCC_AHB1ENR_GPIOBEN|RCC_AHB1ENR_GPIODEN))!=
        (RCC_AHB1ENR_GPIOAEN|RCC_AHB1ENR_GPIOBEN|RCC_AHB1ENR_GPIODEN))return false;
    for(unsigned i=0;i<4;i++){
        GPIO_TypeDef *p=ports[i];uint32_t n=pins[i];
        uint32_t values[6]={p->MODER,p->OTYPER,p->OSPEEDR,p->PUPDR,p->AFR[0],p->ODR};
        uint32_t mode=(values[0]>>(2*n))&3u,af=(values[4]>>(4*n))&15u;
        bool boot=i<3?(mode==2&&af==5):(mode==1&&(values[5]&(1u<<n))&&!(values[1]&(1u<<n)));
        bool debug=i==1&&mode==2&&af==0;
        if(mode!=0&&mode!=3&&!boot&&!debug)return false;
        memcpy(s->pins[i],values,sizeof values);
    }
    amr_critical_enter();__HAL_RCC_SPI1_CLK_ENABLE();
    s->saved_cr1=SPI1->CR1;s->saved_cr2=SPI1->CR2;s->port_saved=true;
    bool inactive=!(s->saved_cr1&SPI_CR1_SPE)&&!(s->saved_cr2&(SPI_CR2_RXDMAEN|SPI_CR2_TXDMAEN));
    amr_critical_exit();return inactive;
}
static void release_port(amr_ota_storage_t *s)
{
    if(!s->port_saved)return;
    if(s->initialized && HAL_SPI_DeInit(&s->spi)!=HAL_OK)s->port_failed=true;
    amr_critical_enter();
    GPIOD->BSRR=GPIO_PIN_3;SPI1->CR1&=~SPI_CR1_SPE;
    SPI1->CR2=s->saved_cr2;SPI1->CR1=s->saved_cr1;
    for(unsigned i=0;i<4;i++){
        GPIO_TypeDef *p=ports[i];uint32_t n=pins[i],*v=s->pins[i];
        masked(&p->MODER,3u<<(2*n),v[0]);masked(&p->OTYPER,1u<<n,v[1]);
        masked(&p->OSPEEDR,3u<<(2*n),v[2]);masked(&p->PUPDR,3u<<(2*n),v[3]);
        masked(&p->AFR[0],15u<<(4*n),v[4]);
        p->BSRR=(v[5]&(1u<<n))?(1u<<n):(1u<<(n+16));
    }
    __HAL_RCC_SPI1_CLK_DISABLE();
    for(unsigned i=0;i<4;i++){
        GPIO_TypeDef *p=ports[i];uint32_t n=pins[i],*v=s->pins[i];
        if((p->MODER&(3u<<(2*n)))!=(v[0]&(3u<<(2*n))) ||
           (p->OTYPER&(1u<<n))!=(v[1]&(1u<<n)) ||
           (p->OSPEEDR&(3u<<(2*n)))!=(v[2]&(3u<<(2*n))) ||
           (p->PUPDR&(3u<<(2*n)))!=(v[3]&(3u<<(2*n))) ||
           (p->AFR[0]&(15u<<(4*n)))!=(v[4]&(15u<<(4*n))) ||
           (p->ODR&(1u<<n))!=(v[5]&(1u<<n)))s->port_failed=true;
    }
    if(RCC->APB2ENR&RCC_APB2ENR_SPI1EN)s->port_failed=true;
    amr_critical_exit();s->initialized=false;s->port_saved=false;
    if(s->port_failed)amr_ota_maintenance_board_end(false);
}
#endif

static bool owns(amr_ota_storage_t *s)
{
    return !__get_IPSR() && s->owner && s->owner==xTaskGetCurrentTaskHandle();
}
static bool readonly_gate(void *context)
{
    amr_ota_storage_t *s=context;
    return !__get_IPSR() && (AMR_OTA_QUERY_INTEGRATION || AMR_OTA_UPLOAD_INTEGRATION || amr_ota_app_readonly()) &&
        amr_ota_app_phase==AMR_TRIAL_CONFIRMED && s->safety_gate(s->gate_context) &&
        (uint32_t)(HAL_GetTick()-s->lease_started_ms)<s->lease_limit_ms;
}
static bool take(void *context)
{
    amr_ota_storage_t *s=context;
    if (__get_IPSR() || !xTaskGetCurrentTaskHandle() || xSemaphoreTake(s->mutex,0)!=pdTRUE) return false;
    s->owner=xTaskGetCurrentTaskHandle();s->lease_started_ms=HAL_GetTick();
#if AMR_OTA_UPLOAD_INTEGRATION
    ota_cooperate_init(&s->cooperate,s->lease_started_ms);
#endif
    return true;
}
static void release(void *context)
{
    amr_ota_storage_t *s=context;
    if (!owns(s)) return;
    if(s->initialized) HAL_GPIO_WritePin(GPIOD,GPIO_PIN_3,GPIO_PIN_SET);
#if AMR_OTA_UPLOAD_INTEGRATION
    release_port(s);
#endif
    s->verified=false;s->owner=NULL;
    (void)xSemaphoreGive(s->mutex);
}
static uintptr_t owner_id(void *context)
{(void)context;return __get_IPSR()?0:(uintptr_t)xTaskGetCurrentTaskHandle();}
static uint32_t millis(void *context){(void)context;return HAL_GetTick();}
static void cooperate(void *context)
{
#if AMR_OTA_UPLOAD_INTEGRATION
    amr_ota_storage_t *s=context;
    if(ota_cooperate_byte(&s->cooperate)){++s->profile.yield_calls;taskYIELD();}
#else
    (void)context;taskYIELD();
#endif
    /* Never feed the hardware watchdog from storage. */
}
static void select_spi(void *context,bool active)
{
    amr_ota_storage_t *s=context;
    if (!owns(s)) return;
    HAL_GPIO_WritePin(GPIOD,GPIO_PIN_3,active?GPIO_PIN_RESET:GPIO_PIN_SET);
    /* Delay only with CS released. In particular, busy polling yields CPU. */
    if(!active){
#if AMR_OTA_UPLOAD_INTEGRATION
        if(ota_cooperate_delay(&s->cooperate,HAL_GetTick())){++s->profile.delay_calls;vTaskDelay(1);}
#else
        vTaskDelay(1);
#endif
    }
}
static bool spi_byte(void *context,uint8_t tx,uint8_t *rx)
{
    amr_ota_storage_t *s=context;
#if AMR_OTA_UPLOAD_INTEGRATION
    uint32_t cause=0;HAL_StatusTypeDef status=HAL_OK;
    if(s->writing&&!amr_ota_maintenance_board_writable())cause=1;
    else if(!owns(s))cause=2;
    else if(!readonly_gate(s))cause=3;
    else {status=HAL_SPI_TransmitReceive(&s->spi,&tx,rx,1,20);if(status!=HAL_OK)cause=4;}
    if(!cause)return true;
    if(!s->first_byte_failure.valid){
        s->first_byte_failure.cause=cause;s->first_byte_failure.stamp_ms=HAL_GetTick();
        s->first_byte_failure.lease_started_ms=s->lease_started_ms;
        s->first_byte_failure.spi_sr=SPI1->SR;s->first_byte_failure.hal_status=(uint32_t)status;
        s->first_byte_failure.writing=s->writing;
        s->first_byte_failure.app_phase_at_capture=(uint32_t)amr_ota_app_phase;
        s->first_byte_failure.lease_limit_ms=s->lease_limit_ms;
        amr_ota_maintenance_board_status(s->first_byte_failure.maintenance);
        s->first_byte_failure.valid=true;
    }
    return false;
#else
    return owns(s) && readonly_gate(s) && HAL_SPI_TransmitReceive(&s->spi,&tx,rx,1,20)==HAL_OK;
#endif
}
static bool read_nor(void *c,uint32_t a,uint8_t *p,size_t n)
{
    amr_ota_storage_t *s=c;
#if AMR_OTA_UPLOAD_INTEGRATION
    uint32_t began=HAL_GetTick();
#endif
    bool ok=owns(s)&&readonly_gate(s)&&amr_ota_nor_read(&s->nor,a,p,n);
#if AMR_OTA_UPLOAD_INTEGRATION
    uint32_t ms=HAL_GetTick()-began;
    ++s->profile.read_calls;s->profile.read_bytes+=(uint32_t)n;s->profile.read_ms+=ms;
    if(a>=AMR_OTA_META_A&&a<AMR_OTA_CANDIDATE){
        ++s->profile.metadata_read_calls;s->profile.metadata_read_bytes+=(uint32_t)n;
        s->profile.metadata_read_ms+=ms;
    }
#endif
    return ok;
}
static bool erase_nor(void *c,uint32_t a)
{
#if AMR_OTA_UPLOAD_INTEGRATION
    amr_ota_storage_t *s=c;
    if(!(owns(s)&&readonly_gate(s)&&s->verified&&amr_ota_maintenance_board_writable()&&
        !(a&(AMR_OTA_SECTOR_SIZE-1u))&&amr_ota_range_contains(AMR_OTA_CANDIDATE,
            AMR_OTA_ROLLBACK-AMR_OTA_CANDIDATE,a,AMR_OTA_SECTOR_SIZE)))return false;
    uint32_t began=HAL_GetTick();
    s->writing=true;bool ok=amr_ota_nor_erase(&s->nor,a);s->writing=false;
    uint32_t ms=HAL_GetTick()-began;++s->profile.erase_calls;s->profile.erase_ms+=ms;
    if(ms>s->profile.erase_max_ms)s->profile.erase_max_ms=ms;
    return ok;
#elif AMR_OTA_QUERY_INTEGRATION
    (void)c;(void)a;return false;
#else
    amr_ota_storage_t *s=c;return owns(s)&&readonly_gate(s)&&s->verified&&amr_ota_nor_erase(&s->nor,a);
#endif
}
static bool write_nor(void *c,uint32_t a,const uint8_t *p,size_t n)
{
#if AMR_OTA_UPLOAD_INTEGRATION
    amr_ota_storage_t *s=c;
    if(!(owns(s)&&readonly_gate(s)&&s->verified&&amr_ota_maintenance_board_writable()&&
        n&&n<=256&&amr_ota_range_contains(AMR_OTA_CANDIDATE,AMR_OTA_ROLLBACK-AMR_OTA_CANDIDATE,a,(uint32_t)n)&&
        ((a&255u)+n<=256u)))return false;
    uint32_t began=HAL_GetTick();
    s->writing=true;bool ok=amr_ota_nor_program(&s->nor,a,p,n);s->writing=false;
    uint32_t ms=HAL_GetTick()-began;++s->profile.program_calls;s->profile.program_bytes+=(uint32_t)n;
    s->profile.program_ms+=ms;if(ms>s->profile.program_max_ms)s->profile.program_max_ms=ms;
    return ok;
#elif AMR_OTA_QUERY_INTEGRATION
    (void)c;(void)a;(void)p;(void)n;return false;
#else
    amr_ota_storage_t *s=c;return owns(s)&&readonly_gate(s)&&s->verified&&amr_ota_nor_program(&s->nor,a,p,n);
#endif
}
static bool snapshot(void *c,amr_ota_metadata_t *m)
{
    amr_ota_storage_t *s=c;unsigned slot;
#if AMR_OTA_UPLOAD_INTEGRATION
    if(!s->verified && !prepare(s))return false;
#endif
    amr_ota_io_t io={s,read_nor,erase_nor,write_nor};
    return owns(s)&&amr_ota_metadata_load(&io,m,&slot)==AMR_OTA_OK;
}
static bool same(const amr_ota_image_t *a,const amr_ota_image_t *b)
{return a->size==b->size&&a->crc32==b->crc32&&a->version==b->version&&
    a->interface_version==b->interface_version&&a->load_address==b->load_address;}
static bool permitted(void *c)
{
    amr_ota_storage_t *s=c;amr_ota_metadata_t m;
#if AMR_OTA_UPLOAD_INTEGRATION
    uint32_t began=HAL_GetTick();
#endif
    bool ok=owns(s)&&readonly_gate(s)&&s->verified&&snapshot(s,&m)&&
#if AMR_OTA_UPLOAD_INTEGRATION
        amr_ota_maintenance_board_writable()&&
#endif
        m.state==AMR_OTA_CONFIRMED&&same(&s->active,&m.active);
#if AMR_OTA_UPLOAD_INTEGRATION
    ++s->profile.permit_calls;s->profile.permit_ms+=HAL_GetTick()-began;
#endif
    return ok;
}
static bool read_app(void *c,uint32_t a,uint8_t *p,size_t n)
{
    amr_ota_storage_t *s=c;
    if(!owns(s)||!p||!n||n>256||!amr_ota_range_contains(AMR_OTA_APP_BASE,AMR_OTA_APP_SIZE,a,(uint32_t)n))return false;
    memcpy(p,(const void *)(uintptr_t)a,n);return true;
}
#if !AMR_OTA_QUERY_INTEGRATION && !AMR_OTA_UPLOAD_INTEGRATION
static bool no_erase(void *c){(void)c;return false;}
static bool no_program(void *c,uint32_t a,const uint8_t *p,size_t n)
{(void)c;(void)a;(void)p;(void)n;return false;}
#endif
static amr_ota_rc_t stage(void *c)
{
#if AMR_OTA_QUERY_INTEGRATION || AMR_OTA_UPLOAD_INTEGRATION
    (void)c;return AMR_OTA_INVALID;
#else
    amr_ota_storage_t *s=c;
    if(!permitted(s))return AMR_OTA_INVALID;
    amr_ota_boot_io_t io={{s,read_nor,erase_nor,write_nor},s,read_app,no_erase,no_program,cooperate};
    return amr_ota_boot_stage(&io,s->lab);
#endif
}
static bool prepare_impl(void *c)
{
    amr_ota_storage_t *s=c;s->verified=false;
    if(!owns(s)||!readonly_gate(s))return false;
    if(!s->initialized){
#if AMR_OTA_UPLOAD_INTEGRATION
        if(!claim_port(s))return false;
#endif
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
       !(owns(s)&&readonly_gate(s))||
       amr_ota_metadata_load(&(amr_ota_io_t){s,read_nor,erase_nor,write_nor},&m,&(unsigned){0})!=AMR_OTA_OK||
       (m.state!=AMR_OTA_CONFIRMED&&m.state!=AMR_OTA_STAGED)||
       !same(&h.image,&m.active)||!amr_ota_image_valid(&m.active))return false;
    uint32_t crc=UINT32_MAX;
#if AMR_OTA_UPLOAD_INTEGRATION
    uint32_t crc_began=HAL_GetTick();
#endif
    bool crc_ok=true;
    for(uint32_t off=0;off<m.active.size;){
        size_t n=m.active.size-off;if(n>256)n=256;
        if(!readonly_gate(s)||!read_app(s,AMR_OTA_APP_BASE+off,bytes,n)||
           (!off&&!amr_ota_vectors_valid(&m.active,bytes))){crc_ok=false;break;}
        crc=amr_ota_crc32_update(crc,bytes,n);off+=(uint32_t)n;vTaskDelay(1);
    }
#if AMR_OTA_UPLOAD_INTEGRATION
    s->profile.active_crc_ms+=HAL_GetTick()-crc_began;
#endif
    if(!crc_ok||(crc^UINT32_MAX)!=m.active.crc32)return false;
    s->active=m.active;s->verified=true;return true;
}
static bool prepare(void *c)
{
#if AMR_OTA_UPLOAD_INTEGRATION
    amr_ota_storage_t *s=c;uint32_t began=HAL_GetTick();
    bool ok=prepare_impl(c);++s->profile.prepare_calls;s->profile.prepare_ms+=HAL_GetTick()-began;
    return ok;
#else
    return prepare_impl(c);
#endif
}
#if AMR_OTA_UPLOAD_INTEGRATION
static bool control_allowed(void *c)
{(void)c;return !__get_IPSR()&&amr_ota_app_phase==AMR_TRIAL_CONFIRMED;}
static bool reserve_only(void *c){amr_ota_storage_t *s=c;s->verified=false;return owns(s)&&control_allowed(s);}
static bool enter_control(void *c,uint32_t session)
{(void)c;return amr_ota_maintenance_board_enter(session);}
static bool exit_control(void *c,uint32_t session)
{(void)c;return amr_ota_maintenance_board_exit(session);}
static void status_control(void *c,uint32_t words[12])
{(void)c;amr_ota_maintenance_board_status(words);}
static bool begin_control(void *c,uint32_t session)
{
    amr_ota_storage_t *s=c;
    if(!owns(s)||!readonly_gate(s)||!amr_ota_maintenance_board_begin(session))return false;
    if(!s->verified&&!prepare(s)){amr_ota_maintenance_board_end(false);return false;}
    return true;
}
static void end_control(void *c,bool success)
{(void)c;amr_ota_maintenance_board_end(success);}
static void lost_control(void *c,uint32_t session)
{(void)c;amr_ota_maintenance_board_lost(session);}
static const amr_ota_maintenance_ops_t control_ops={enter_control,exit_control,status_control,
    readonly_gate,begin_control,end_control,lost_control,false};
#endif
bool amr_ota_storage_create(amr_ota_storage_t *s,bool (*gate)(void *),void *ctx,
    bool lab,uint32_t idle,uint32_t lease,amr_ota_worker_io_t *out)
{
    if(!s||!gate||!out||__get_IPSR()||!idle||idle>=0x80000000u||!lease||lease>=0x80000000u)return false;
    memset(s,0,sizeof *s);s->safety_gate=gate;s->gate_context=ctx;s->lab=lab && !AMR_OTA_QUERY_INTEGRATION;s->lease_limit_ms=lease;
    s->mutex=xSemaphoreCreateMutexStatic(&s->mutex_storage);if(!s->mutex)return false;
    memset(out,0,sizeof *out);out->context=s;out->try_lock=take;out->unlock=release;
    out->owner_id=owner_id;out->readonly_allowed=readonly_gate;out->prepare=prepare;
    out->download=(amr_ota_download_io_t){{s,read_nor,erase_nor,write_nor},s,permitted,millis,stage};
    /* Explicit reset remains unbound until bounded TCP TX completion is designed. */
    out->protocol=(amr_ota_protocol_io_t){s,snapshot,NULL,NULL,5000,AMR_OTA_QUERY_INTEGRATION!=0,NULL};
#if AMR_OTA_UPLOAD_INTEGRATION
    out->readonly_allowed=control_allowed;out->prepare=reserve_only;
    out->protocol.maintenance=&control_ops;
#endif
    out->idle_timeout_ms=idle;out->lease_timeout_ms=lease;out->unsigned_lab=s->lab;return true;
}
