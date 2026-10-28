#include "amr_test.h"
#include "can_tx_gate.h"
#include "canopen.h"
#include "zero_retry.h"
#include <string.h>

extern int amr_test_critical_depth;
static bool ready;
static unsigned free_count, submit_count, fail_at;
static amr_can_frame_t sent[512];
static bool is_ready(void) { TEST_CHECK(amr_test_critical_depth > 0); return ready; }
static uint32_t slots(void) { TEST_CHECK(amr_test_critical_depth > 0); return free_count; }
static amr_rc_t submit(const amr_can_frame_t *f)
{
    TEST_CHECK(amr_test_critical_depth > 0);
    if (submit_count == fail_at) { return AMR_ERR_IO; }
    TEST_CHECK(free_count > 0u);
    if (free_count == 0u) { return AMR_ERR_BUSY; }
    sent[submit_count++] = *f;
    --free_count;
    return AMR_OK;
}
static amr_time_us_t gate_time;
static amr_time_us_t clock_now(void) { return gate_time; }
static const amr_can_tx_ops_t ops = {.ready=is_ready, .free_slots=slots, .submit=submit, .clock_us=clock_now};
static amr_can_tx_gate_t gate;
static amr_can_frame_t frame(uint32_t id, uint32_t value)
{
    amr_can_frame_t f = {0}; f.id=id; f.dlc=4u;
    for (unsigned i=0u;i<4u;++i) { f.data[i]=(uint8_t)(value>>(8u*i)); }
    return f;
}
static void reset(unsigned available)
{ ready=true; free_count=available; submit_count=0u; fail_at=UINT32_MAX; gate=(amr_can_tx_gate_t){0}; gate_time=0u; }
static amr_can_tx_result_t pair_sender(const amr_can_frame_t frames[2])
{ return amr_can_tx_submit(frames,2u,&ops,&gate); }
static amr_rc_t one_sender(uint32_t id,const uint8_t *data,uint8_t dlc)
{
    amr_can_frame_t f={0}; f.id=id; f.dlc=dlc;
    memcpy(f.data,data,dlc);
    return amr_can_tx_submit(&f,1u,&ops,&gate).rc;
}
void test_can_tx_gate(void)
{
    amr_can_frame_t frames[2] = {frame(0x401u,0u),frame(0x402u,0u)};
    amr_can_tx_result_t r;
    TEST_BEGIN("Mailbox gate: pair capacity rejection never submits a half pair");
    for (unsigned available=0u;available<=3u;++available) {
        reset(available);
        r=amr_can_tx_submit(frames,2u,&ops,&gate);
        TEST_EQ(r.rc, available>=2u ? AMR_OK : AMR_ERR_BUSY);
        TEST_EQ(r.submitted, available>=2u ? 3u : 0u);
        TEST_EQ(submit_count, available>=2u ? 2u : 0u);
        TEST_EQ(r.deferred, available<2u);
        TEST_EQ(amr_test_critical_depth,0);
    }
    frames[0]=frame(0x401u,(uint32_t)-17);
    frames[1]=frame(0x402u,17u);
    reset(2u); r=amr_can_tx_submit(frames,2u,&ops,&gate);
    TEST_EQ(r.rc,AMR_ERR_BUSY); TEST_EQ(submit_count,0u);
    reset(3u); r=amr_can_tx_submit(frames,2u,&ops,&gate);
    TEST_EQ(r.rc,AMR_OK); TEST_EQ(free_count,1u);
    TEST_EQ(sent[0].data[0],239u); TEST_EQ(sent[1].data[0],17u);
    TEST_BEGIN("Background traffic reserves two slots; parking zero uses the last slot");
    amr_can_frame_t background={0}; background.id=0x080u;
    reset(3u); r=amr_can_tx_submit(&background,1u,&ops,&gate);
    TEST_EQ(r.rc,AMR_OK); TEST_EQ(free_count,2u);
    r=amr_can_tx_submit(&background,1u,&ops,&gate);
    TEST_EQ(r.rc,AMR_ERR_BUSY); TEST_CHECK(r.deferred); TEST_EQ(submit_count,1u);
    amr_can_frame_t park=frame(0x403u,0u);
    reset(1u); r=amr_can_tx_submit(&park,1u,&ops,&gate);
    TEST_EQ(r.rc,AMR_OK); TEST_EQ(free_count,0u);
    park=frame(0x403u,100u);
    reset(1u); r=amr_can_tx_submit(&park,1u,&ops,&gate);
    TEST_EQ(r.rc,AMR_OK); TEST_EQ(submit_count,1u);
    /* Two wheels plus one moving mechanism must not starve the mechanism. */
    reset(3u);r=amr_can_tx_submit(frames,2u,&ops,&gate);TEST_EQ(r.rc,AMR_OK);
    r=amr_can_tx_submit(&park,1u,&ops,&gate);TEST_EQ(r.rc,AMR_OK);TEST_EQ(free_count,0u);
    amr_can_frame_t shutdown={0}; shutdown.id=0x603u;shutdown.dlc=8u;
    shutdown.data[0]=0x2bu;shutdown.data[1]=0x40u;shutdown.data[2]=0x60u;shutdown.data[4]=6u;
    reset(1u); r=amr_can_tx_submit(&shutdown,1u,&ops,&gate);
    TEST_EQ(r.rc,AMR_OK);
    shutdown.data[4]=15u;reset(1u);r=amr_can_tx_submit(&shutdown,1u,&ops,&gate);
    TEST_EQ(r.rc,AMR_ERR_BUSY);TEST_EQ(submit_count,0u);

    TEST_BEGIN("Pending pair temporarily blocks background; abandoned reservation expires");
    reset(3u);
    r=amr_can_tx_submit(&background,1u,&ops,&gate);TEST_EQ(r.rc,AMR_OK);
    r=amr_can_tx_submit(frames,2u,&ops,&gate);TEST_EQ(r.rc,AMR_ERR_BUSY);
    TEST_CHECK(gate.pair_pending);
    gate_time=1000u;free_count=3u;
    const unsigned before=submit_count;
    r=amr_can_tx_submit(&background,1u,&ops,&gate);
    TEST_EQ(r.rc,AMR_ERR_BUSY);TEST_EQ(submit_count,before);
    gate_time=5000u;
    r=amr_can_tx_submit(frames,2u,&ops,&gate);
    TEST_EQ(r.rc,AMR_OK);TEST_CHECK(!gate.pair_pending);TEST_EQ(free_count,1u);
    gate_time=6000u;free_count=3u;
    r=amr_can_tx_submit(&background,1u,&ops,&gate);TEST_EQ(r.rc,AMR_OK);
    gate_time=10000u;free_count=2u;
    r=amr_can_tx_submit(frames,2u,&ops,&gate);TEST_EQ(r.rc,AMR_ERR_BUSY);
    gate_time=19999u;free_count=3u;
    r=amr_can_tx_submit(&background,1u,&ops,&gate);TEST_EQ(r.rc,AMR_ERR_BUSY);
    gate_time=20000u;
    r=amr_can_tx_submit(&background,1u,&ops,&gate);TEST_EQ(r.rc,AMR_OK);
    TEST_CHECK(!gate.pair_pending);
    /* Reservation never contains a frame: the caller must still provide a fresh pair. */
    TEST_EQ(sent[submit_count-1u].id,0x080u);

    TEST_BEGIN("100ms saturated background offers: pairs and background both make progress");
    reset(3u);
    unsigned pair_ok=0u, background_ok=0u;
    for (unsigned tick=0u;tick<100u;++tick) {
        gate_time=tick*1000u;
        if (free_count<3u) { ++free_count; } /* one physical mailbox drains per ms. */
        r=amr_can_tx_submit(&background,1u,&ops,&gate);
        if (r.rc==AMR_OK) { ++background_ok; }
        if (tick%5u==0u) {
            const unsigned before_pair=submit_count;
            r=amr_can_tx_submit(frames,2u,&ops,&gate);
            if (r.rc==AMR_OK) { ++pair_ok; TEST_EQ(r.submitted,3u); }
            else { TEST_EQ(submit_count,before_pair); TEST_EQ(r.submitted,0u); }
        }
    }
    TEST_CHECK(pair_ok>0u);TEST_CHECK(background_ok>0u);
    TEST_CHECK(pair_ok>=9u);TEST_EQ(amr_test_critical_depth,0);

    TEST_BEGIN("Unexpected second hardware error reports partial submission honestly");
    reset(3u);fail_at=1u;r=amr_can_tx_submit(frames,2u,&ops,&gate);
    TEST_EQ(r.rc,AMR_ERR_IO);TEST_EQ(r.submitted,1u);TEST_CHECK(!r.deferred);
    TEST_EQ(submit_count,1u);TEST_EQ(amr_test_critical_depth,0);
    reset(3u);ready=false;r=amr_can_tx_submit(frames,2u,&ops,&gate);
    TEST_EQ(r.rc,AMR_ERR_NOT_READY);TEST_EQ(submit_count,0u);
    r=amr_can_tx_submit(NULL,2u,&ops,&gate);TEST_EQ(r.rc,AMR_ERR_PARAM);
    r=amr_can_tx_submit(frames,3u,&ops,&gate);TEST_EQ(r.rc,AMR_ERR_PARAM);
    frames[1].id=frames[0].id;r=amr_can_tx_submit(frames,2u,&ops,&gate);TEST_EQ(r.rc,AMR_ERR_PARAM);
    frames[1]=frame(0x402u,0u);

    TEST_BEGIN("Real CANopen pair path: deferred targets cannot imply success");
    const amr_canopen_bus_ops_t bus={.send=one_sender,.send_pair=pair_sender};
    amr_canopen_init(&bus);reset(1u);
    TEST_EQ(amr_canopen_send_target_pair(1u,0,2u,0),AMR_ERR_BUSY);
    TEST_EQ(submit_count,0u);
    amr_co_target_diag_t diag;amr_canopen_get_target_diag(&diag);
    TEST_EQ(diag.total,2u);TEST_EQ(diag.by_node[0],1u);TEST_EQ(diag.by_node[1],1u);
    TEST_CHECK(diag.history[0].deferred && diag.history[1].deferred);
    reset(3u);TEST_EQ(amr_canopen_send_target_pair(1u,0,2u,0),AMR_OK);
    TEST_EQ(submit_count,2u);TEST_EQ(sent[0].id,0x401u);TEST_EQ(sent[1].id,0x402u);
    amr_canopen_get_target_diag(&diag);TEST_EQ(diag.total,2u);
    for(unsigned i=4u;i<8u;++i){TEST_EQ(sent[0].data[i],0u);TEST_EQ(sent[1].data[i],0u);}

    TEST_BEGIN("Busy zero keeps the same role and retries only every 10ms");
    amr_zero_retry_t z={0};
    TEST_CHECK(amr_zero_retry_due(&z,1000u,true));
    amr_zero_retry_result(&z,1000u,AMR_ERR_BUSY);
    TEST_CHECK(!z.which);TEST_EQ(z.cycle_at,0u);
    TEST_CHECK(!amr_zero_retry_due(&z,6000u,false));
    TEST_CHECK(!amr_zero_retry_due(&z,6000u,true));
    TEST_CHECK(amr_zero_retry_due(&z,11000u,false));
    amr_zero_retry_result(&z,11000u,AMR_OK);
    TEST_CHECK(z.which);TEST_CHECK(!z.busy);TEST_EQ(z.cycle_at,11000u);
    TEST_CHECK(!amr_zero_retry_due(&z,11001u,false));
    TEST_CHECK(amr_zero_retry_due(&z,111000u,false));
    amr_zero_retry_result(&z,UINT32_MAX-4999u,AMR_ERR_BUSY);
    TEST_CHECK(!amr_zero_retry_due(&z,4999u,false));
    TEST_CHECK(amr_zero_retry_due(&z,5000u,false));
    TEST_EQ(amr_test_critical_depth,0);
}
