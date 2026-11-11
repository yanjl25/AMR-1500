#include "ota_tcp_board.h"
#include "ota_storage_board.h"
#include "ota_stationary.h"
#if AMR_OTA_UPLOAD_INTEGRATION
#include "ota_maintenance_board.h"
#endif
#include "critical.h"
#include "lwip/sockets.h"
#include "lwip/errno.h"
#include <string.h>
#if (!AMR_OTA_MIGRATION_READONLY && !AMR_OTA_QUERY_INTEGRATION && !AMR_OTA_UPLOAD_INTEGRATION) || !AMR_OTA_TCP_SERVER
#error "QUERY server requires an explicit commissioning or integration profile"
#endif
#if AMR_OTA_UPLOAD_INTEGRATION
const uint32_t amr_ota_upload_policy_marker=UINT32_C(0x55504C44);
const uint32_t amr_ota_query_policy_marker=0;
#else
const uint32_t amr_ota_query_policy_marker=UINT32_C(0x51525931);
#endif
#if AMR_OTA_QUERY_INTEGRATION
const uint32_t amr_ota_integration_query_marker=UINT32_C(0x51494E54);
#endif
static StaticTask_t tcb;
static StackType_t stack[2048];
static amr_ota_storage_t storage;
static amr_ota_worker_t worker;
static state_snapshot_t state;
static amr_startup_status_t startup;
static amr_motor_status_t motors[4];
static bool started,tracking,cached,have_cache;
static uint32_t cache_ms,previous_ms,healthy_ms;
#if AMR_OTA_UPLOAD_INTEGRATION
/* OTA-GATE diagnostic region: consumed unchanged by the host gate harness.
 * This task is the only writer. Live snapshots remain private to safety_gate.
 * Freeze only a refusal while storage is owned, not normal boot qualification.
 * CCM is NOLOAD: clear valid explicitly before the task's first gate call. */
static struct {
    uint32_t sample_ms,now_us,previous_ms,healthy_ms;
    amr_ota_stationary_result_t result;
    bool tracking;
} gate_evaluation;
static volatile struct {
    uint32_t version,branch,called_ms,captured_ms,cache_ms,previous_ms,healthy_ms;
    uintptr_t owner;
    uint32_t connection,opened_ms,lease_started_ms,lease_limit_ms;
    bool tracking,cached;
    struct {
        uint32_t sample_ms,now_us,previous_ms,healthy_ms;
        amr_ota_stationary_result_t result;
        bool tracking;
    } evaluation;
    amr_startup_status_t startup;
    state_safety_t safety;
    amr_motor_status_t motors[4];
    amr_ota_speed_limits_t speed_limits;
    bool valid;
} first_gate_rejection __attribute__((section(".ccmram"),aligned(8)));
/* End OTA-GATE diagnostic region. branch:1 sources,2 qualification,3 cache. */
#endif
/* Read-only SWD observability; not part of the existing task-table minimum. */
volatile uint32_t amr_ota_tcp_stack_free_bytes;
#if AMR_OTA_UPLOAD_INTEGRATION
/* Passive SWD totals, HAL ms incl. scheduling. recv includes peer idle time;
 * feed includes nested storage work. These spans overlap, not additive CPU. */
static volatile struct {
    uint32_t recv_calls,recv_ms,recv_bytes,send_calls,send_ms,send_bytes;
    uint32_t feed_calls,feed_ms,feed_max_ms;
} amr_ota_tcp_profile;
/* Keep the first FINISH evidence when later STATUS connections reinit worker.
 * RAM only: reset clears it; the PC recorder must persist it before reset.
 * close_reason: 1 poll/gate/deadline, 2 peer EOF, 3 recv error,
 * 4 parser/feed/emit failure, 5 explicit EXIT completion. */
static volatile struct {
    uint32_t connection,finish_connection,close_reason,close_errno,closed_ms;
    int32_t send_result,send_errno;
    uint32_t send_deadline;
    amr_ota_finish_trace_t finish;
    amr_ota_reply_trace_t reply;
} amr_ota_tcp_diagnostics;
static void save_finish(void)
{
    if(worker.protocol.reply_trace.opcode!=AMR_UP_FINISH)return;
    if(amr_ota_tcp_diagnostics.finish_connection &&
       (amr_ota_tcp_diagnostics.finish_connection!=amr_ota_tcp_diagnostics.connection ||
        amr_ota_tcp_diagnostics.reply.started_ms!=worker.protocol.reply_trace.started_ms))return;
    amr_ota_tcp_diagnostics.finish_connection=amr_ota_tcp_diagnostics.connection;
    amr_ota_tcp_diagnostics.finish=worker.download.finish;
    amr_ota_tcp_diagnostics.reply=worker.protocol.reply_trace;
}
#endif
#if AMR_OTA_UPLOAD_INTEGRATION
static void freeze_gate_rejection(uint32_t branch,uint32_t ms)
{
    if(!storage.owner || first_gate_rejection.valid)return;
    first_gate_rejection.version=2;first_gate_rejection.branch=branch;
    first_gate_rejection.called_ms=ms;first_gate_rejection.captured_ms=(uint32_t)xTaskGetTickCount();
    first_gate_rejection.cache_ms=cache_ms;first_gate_rejection.previous_ms=previous_ms;
    first_gate_rejection.healthy_ms=healthy_ms;first_gate_rejection.owner=(uintptr_t)storage.owner;
    first_gate_rejection.connection=amr_ota_tcp_diagnostics.connection;
    first_gate_rejection.opened_ms=worker.opened_ms;
    first_gate_rejection.lease_started_ms=storage.lease_started_ms;
    first_gate_rejection.lease_limit_ms=storage.lease_limit_ms;
    first_gate_rejection.tracking=tracking;first_gate_rejection.cached=cached;
    first_gate_rejection.evaluation.sample_ms=gate_evaluation.sample_ms;
    first_gate_rejection.evaluation.now_us=gate_evaluation.now_us;
    first_gate_rejection.evaluation.previous_ms=gate_evaluation.previous_ms;
    first_gate_rejection.evaluation.healthy_ms=gate_evaluation.healthy_ms;
    first_gate_rejection.evaluation.result=gate_evaluation.result;
    first_gate_rejection.evaluation.tracking=gate_evaluation.tracking;
    first_gate_rejection.startup=startup;first_gate_rejection.safety=state.safety;
    for(unsigned i=0;i<4;i++)first_gate_rejection.motors[i]=motors[i];
    first_gate_rejection.speed_limits=*amr_ota_maintenance_board_speed_limits();
    first_gate_rejection.valid=true; /* immutable publication, always last */
}
#endif
static bool safety_gate(void *context)
{
    (void)context;
    uint32_t ms=(uint32_t)xTaskGetTickCount();
    if(have_cache && ms==cache_ms){
#if AMR_OTA_UPLOAD_INTEGRATION
        if(!cached)freeze_gate_rejection(3,ms);
#endif
        return cached;
    }
    have_cache=true;cache_ms=ms;
    amr_startup_read(&startup);state_snapshot_read(&state);
    amr_critical_enter();
    for(unsigned i=0;i<4;i++)amr_motor_read_status((amr_motor_role_t)i,&motors[i]);
    amr_critical_exit();
    amr_time_us_t now=(uint32_t)xTaskGetTickCount()*1000u;
    const bool safe=
#if AMR_OTA_UPLOAD_INTEGRATION
        amr_ota_stationary_with_limits(&startup,&state.safety,motors,now,
            amr_ota_maintenance_board_speed_limits(),&gate_evaluation.result);
#elif AMR_OTA_QUERY_INTEGRATION
        amr_ota_query_stationary(&startup,&state.safety,motors,now);
#else
        amr_ota_stationary(&startup,&state.safety,motors,now);
#endif
#if AMR_OTA_UPLOAD_INTEGRATION
    gate_evaluation.sample_ms=ms;gate_evaluation.now_us=now;
    gate_evaluation.previous_ms=previous_ms;gate_evaluation.healthy_ms=healthy_ms;
    gate_evaluation.tracking=tracking;
#endif
    if(!safe){
        tracking=false;cached=false;
#if AMR_OTA_UPLOAD_INTEGRATION
        freeze_gate_rejection(1,ms);
#endif
        return false;
    }
    if(!tracking || (uint32_t)(ms-previous_ms)>100u){tracking=true;healthy_ms=ms;}
    previous_ms=ms;cached=(uint32_t)(ms-healthy_ms)>=1000u;
#if AMR_OTA_UPLOAD_INTEGRATION
    if(!cached)freeze_gate_rejection(2,ms);
#endif
    return cached;
}
static bool emit(void *context,const uint8_t *p,size_t size)
{
    int fd=*(int *)context;uint32_t began=HAL_GetTick();
    while(size){
        /* RAM status/denial replies must remain available when admission fails. */
#if !AMR_OTA_UPLOAD_INTEGRATION
        if(!safety_gate(NULL))return false;
#endif
        if((uint32_t)(HAL_GetTick()-began)>=200u){
#if AMR_OTA_UPLOAD_INTEGRATION
            if(worker.protocol.reply_trace.opcode==AMR_UP_FINISH){
                amr_ota_tcp_diagnostics.send_deadline=1;save_finish();
            }
#endif
            return false;
        }
#if AMR_OTA_UPLOAD_INTEGRATION
        uint32_t io_began=HAL_GetTick();
        save_finish();
#endif
        int sent=lwip_send(fd,p,size,0);
#if AMR_OTA_UPLOAD_INTEGRATION
        if(worker.protocol.reply_trace.opcode==AMR_UP_FINISH){
            amr_ota_tcp_diagnostics.send_result=sent;
            amr_ota_tcp_diagnostics.send_errno=sent<=0?errno:0;
        }
        ++amr_ota_tcp_profile.send_calls;amr_ota_tcp_profile.send_ms+=HAL_GetTick()-io_began;
        if(sent>0)amr_ota_tcp_profile.send_bytes+=(uint32_t)sent;
#endif
        if(sent<=0)return false;
        p+=sent;size-=(size_t)sent;
    }
    return true;
}
static void task(void *unused)
{
    (void)unused;amr_ota_worker_io_t io;
#if AMR_OTA_UPLOAD_INTEGRATION
    first_gate_rejection.valid=false;
#endif
    /* The explicit lab profile has a longer bounded connection lease; query
     * profiles retain their existing budget. Neither binds a reset callback. */
    const uint32_t lease_ms=AMR_OTA_UPLOAD_INTEGRATION ?
        AMR_OTA_TCP_UPLOAD_LEASE_MS : AMR_OTA_TCP_QUERY_LEASE_MS;
    if(!amr_ota_storage_create(&storage,safety_gate,NULL,AMR_OTA_UPLOAD_INTEGRATION!=0,
                               AMR_OTA_TCP_IDLE_MS,lease_ms,&io))goto stopped;
    io.protocol.query_only=AMR_OTA_UPLOAD_INTEGRATION==0;
    if(!amr_ota_worker_init(&worker,&io))goto stopped;
    int listener=lwip_socket(AF_INET,SOCK_STREAM,0);
    if(listener<0)goto stopped;
    struct sockaddr_in address={0};address.sin_family=AF_INET;
    address.sin_addr.s_addr=PP_HTONL(INADDR_ANY);address.sin_port=htons(8890);
    struct timeval timeout={0,20000};
    if(lwip_setsockopt(listener,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof timeout)<0||
       lwip_bind(listener,(struct sockaddr *)&address,sizeof address)<0||lwip_listen(listener,1)<0){
        lwip_close(listener);goto stopped;
    }
    for(;;){
        amr_ota_tcp_stack_free_bytes=(uint32_t)uxTaskGetStackHighWaterMark(NULL)*sizeof(StackType_t);
        (void)safety_gate(NULL);
        int fd=lwip_accept(listener,NULL,NULL);
        if(fd<0){vTaskDelay(10);continue;}
#if AMR_OTA_UPLOAD_INTEGRATION
        ++amr_ota_tcp_diagnostics.connection;
#endif
        struct timeval send_timeout={0,100000};
        struct linger no_linger={1,0};
        if(lwip_setsockopt(fd,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof timeout)<0||
           lwip_setsockopt(fd,SOL_SOCKET,SO_SNDTIMEO,&send_timeout,sizeof send_timeout)<0||
           lwip_setsockopt(fd,SOL_SOCKET,SO_LINGER,&no_linger,sizeof no_linger)<0||
           !amr_ota_worker_open(&worker)){lwip_close(fd);continue;}
        uint8_t bytes[288];
#if AMR_OTA_UPLOAD_INTEGRATION
        uint32_t close_reason=0;int close_errno=0;
#endif
        for(;;){
            /* Admission is continuously observed while a control connection
             * is idle too. Otherwise the next request starts a new one-second
             * qualification after an artificial >100ms observation gap. */
            (void)safety_gate(NULL);
            if(!amr_ota_worker_poll(&worker)){
#if AMR_OTA_UPLOAD_INTEGRATION
                close_reason=worker.protocol.close_after_response?5u:1u;
#endif
                break;
            }
#if AMR_OTA_UPLOAD_INTEGRATION
            uint32_t io_began=HAL_GetTick();
#endif
            int n=lwip_recv(fd,bytes,sizeof bytes,0);
#if AMR_OTA_UPLOAD_INTEGRATION
            ++amr_ota_tcp_profile.recv_calls;amr_ota_tcp_profile.recv_ms+=HAL_GetTick()-io_began;
            if(n>0)amr_ota_tcp_profile.recv_bytes+=(uint32_t)n;
#endif
            if(n==0){
#if AMR_OTA_UPLOAD_INTEGRATION
                close_reason=2;
#endif
                break;
            }
            if(n<0){if(errno==EWOULDBLOCK||errno==EAGAIN)continue;
#if AMR_OTA_UPLOAD_INTEGRATION
                close_reason=3;close_errno=errno;
#endif
                break;
            }
#if AMR_OTA_UPLOAD_INTEGRATION
            uint32_t feed_began=HAL_GetTick();
#endif
            bool ok=amr_ota_worker_feed(&worker,bytes,(size_t)n,emit,&fd);
#if AMR_OTA_UPLOAD_INTEGRATION
            uint32_t feed_ms=HAL_GetTick()-feed_began;
            ++amr_ota_tcp_profile.feed_calls;amr_ota_tcp_profile.feed_ms+=feed_ms;
            if(feed_ms>amr_ota_tcp_profile.feed_max_ms)amr_ota_tcp_profile.feed_max_ms=feed_ms;
            save_finish();
#endif
            if(!ok){
#if AMR_OTA_UPLOAD_INTEGRATION
                close_reason=4;
#endif
                break;
            }
        }
#if AMR_OTA_UPLOAD_INTEGRATION
        if(amr_ota_tcp_diagnostics.finish_connection==amr_ota_tcp_diagnostics.connection &&
           !amr_ota_tcp_diagnostics.close_reason){
            amr_ota_tcp_diagnostics.close_reason=close_reason;
            amr_ota_tcp_diagnostics.close_errno=close_errno;
            amr_ota_tcp_diagnostics.closed_ms=HAL_GetTick();
        }
#endif
        if(worker.active)(void)amr_ota_worker_close(&worker);
#if AMR_OTA_UPLOAD_INTEGRATION
        /* Bounded FIN/drain after EXIT ACK. Never turn a lost ACK into recovery. */
        if(worker.protocol.close_after_response){
            (void)lwip_shutdown(fd,SHUT_WR);
            uint32_t until=HAL_GetTick();
            while((uint32_t)(HAL_GetTick()-until)<200u){
                int n=lwip_recv(fd,bytes,sizeof bytes,0);
                if(n==0 || (n<0&&errno!=EWOULDBLOCK&&errno!=EAGAIN))break;
            }
        }
#endif
        lwip_close(fd);
    }
stopped:
    /* No blind network/GPIO retry, no watchdog feed or reset. */
    vTaskSuspend(NULL);for(;;){}
}
bool amr_ota_tcp_start(void)
{
    if(started)return false;
    started=true;
    return xTaskCreateStatic(task,"ota-query",2048,NULL,1,stack,&tcb)!=NULL;
}
