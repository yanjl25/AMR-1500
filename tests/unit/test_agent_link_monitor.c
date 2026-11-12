#include "../../app/agent_link_monitor.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    /* Every production state publisher has its own failure/recovery history. */
    for(unsigned topic=0;topic<AMR_AGENT_STATE_TOPIC_COUNT;topic++){
        amr_agent_monitor_t p={0};amr_agent_monitor_connected(&p,0);
        const amr_agent_exit_t reason=(amr_agent_exit_t)(AMR_AGENT_EXIT_ODOM+topic);
        for(unsigned n=0;n<100;n++){
            assert(!amr_agent_state_publish_result(&p,reason,false,7));
            assert(!amr_agent_state_publish_result(&p,reason,true,0));
        }
        assert(p.publish_failures[topic]==100 && p.publish_recoveries[topic]==100);
        assert(!amr_agent_state_publish_result(&p,reason,false,8));
        assert(!amr_agent_state_publish_result(&p,reason,false,9));
        /* Success on every other Topic and on Agent probe cannot hide this loss. */
        for(unsigned other=0;other<AMR_AGENT_STATE_TOPIC_COUNT;other++){
            if(other!=topic){assert(!amr_agent_state_publish_result(&p,
                (amr_agent_exit_t)(AMR_AGENT_EXIT_ODOM+other),true,0));}
        }
        assert(!amr_agent_probe_result(&p,true,0,100));
        assert(p.publish_consecutive[topic]==2 && p.online && p.disconnects==0);
        assert(amr_agent_state_publish_result(&p,reason,false,10));
        assert(p.publish_consecutive[topic]==3 && p.publish_last_error[topic]==10);
        assert(amr_agent_state_publish_result(&p,reason,false,11));
        assert(p.publish_consecutive[topic]==3); /* saturating streak */
        amr_agent_exit_snapshot_t exit={.stamp_ms=101,.reason=(uint32_t)reason,.code=11};
        amr_agent_monitor_exit(&p,&exit);
        assert(p.disconnects==1 && p.first_disconnect.reason==(uint32_t)reason);
        const uint32_t total=p.publish_failures[topic];
        amr_agent_monitor_connected(&p,200);
        assert(p.publish_consecutive[topic]==0 && p.publish_failures[topic]==total);
        assert(!amr_agent_state_publish_result(&p,reason,false,12));
        assert(!amr_agent_state_publish_result(&p,reason,false,13));
        assert(!amr_agent_state_publish_result(&p,reason,true,0));
        assert(p.publish_consecutive[topic]==0 && p.publish_last_error[topic]==13);
    }
    amr_agent_monitor_t two={0};
    amr_agent_monitor_connected(&two,0);
    assert(!amr_agent_probe_result(&two,false,7,1050));
    assert(!amr_agent_probe_result(&two,false,7,1150));
    assert(!amr_agent_probe_result(&two,true,0,1201));
    assert(two.online && two.recovered_probes==1 && two.consecutive_failures==0);
    amr_agent_monitor_t m={0};
    amr_agent_monitor_connected(&m,100);
    assert(!amr_agent_probe_due(&m,1099));assert(amr_agent_probe_due(&m,1100));
    assert(!amr_agent_probe_result(&m,false,7,1150));
    assert(m.online && m.disconnects==0 && m.consecutive_failures==1);
    assert(!amr_agent_probe_due(&m,1199));assert(amr_agent_probe_due(&m,1200));
    assert(!amr_agent_probe_result(&m,true,0,1203));
    assert(m.recovered_probes==1 && m.consecutive_failures==0);
    assert(!amr_agent_probe_due(&m,2202));assert(amr_agent_probe_due(&m,2203));
    assert(!amr_agent_probe_result(&m,false,7,2253));
    assert(!amr_agent_probe_result(&m,false,7,2353));
    assert(amr_agent_probe_result(&m,false,7,2453));
    assert(m.probe_failures==4 && m.probe_attempts==5 && m.last_probe_code==7);
    amr_agent_exit_snapshot_t loss={.stamp_ms=2453,.reason=AMR_AGENT_EXIT_PROBE,
        .code=7,.init_state=4,.permits=31,.action_epoch=1};
    amr_agent_monitor_exit(&m,&loss);
    assert(!m.online && m.disconnects==1 && m.have_first_disconnect);
    assert(m.first_disconnect.init_state==4 && m.first_disconnect.permits==31);
    amr_agent_monitor_connected(&m,4000);
    assert(m.consecutive_failures==0 && m.session_starts==2);
    loss.reason=AMR_AGENT_EXIT_NET;loss.stamp_ms=4001;loss.permits=0;
    amr_agent_monitor_exit(&m,&loss); /* physical link loss does not wait for probes */
    assert(m.disconnects==2 && m.reason_counts[AMR_AGENT_EXIT_NET]==1);
    assert(m.first_disconnect.stamp_ms==2453 && m.last_exit.stamp_ms==4001);
    loss.reason=AMR_AGENT_EXIT_INIT;
    amr_agent_monitor_exit(&m,&loss);
    assert(m.init_failures==1 && m.disconnects==2);
    assert(m.last_exit.reason==AMR_AGENT_EXIT_INIT);
    assert(m.last_disconnect.reason==AMR_AGENT_EXIT_NET && m.last_disconnect.stamp_ms==4001);
    /* Unsigned clock wrap and a recovered streak immediately before it. */
    amr_agent_monitor_connected(&m,UINT32_MAX-499);
    assert(!amr_agent_probe_due(&m,499));assert(amr_agent_probe_due(&m,500));
    assert(!amr_agent_probe_result(&m,false,7,UINT32_MAX-24));
    assert(!amr_agent_probe_due(&m,24));assert(amr_agent_probe_due(&m,25));
    assert(!amr_agent_probe_result(&m,true,0,25));
    /* Alternating isolated losses never become three consecutive failures. */
    for(unsigned i=0;i<100;i++){
        assert(!amr_agent_probe_result(&m,false,7,i*2000+100));
        assert(!amr_agent_probe_result(&m,true,0,i*2000+150));
    }
    assert(m.online && m.consecutive_failures==0 && m.disconnects==2);
    puts("Agent monitor: single/dual transient loss recovery, third failure, physical loss, snapshots, reconnect and time wrap PASS");
    return 0;
}
