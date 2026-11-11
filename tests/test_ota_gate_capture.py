"""Compile the actual board safety_gate/freeze code with controlled snapshots.

No HAL, TCP or target. Actual stationary/diagnostic predicates are linked; only
snapshot acquisition, clock and storage ownership are host fixtures.
"""
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
GCC = sys.argv.pop(1)


class GateCaptureTests(unittest.TestCase):
    def test_actual_gate_cache_qualification_freeze_and_immutable_inputs(self):
        code = (ROOT/'app/ota_tcp_board.c').read_text(encoding='utf-8')
        globals_ = code[code.index('static state_snapshot_t state;'):code.index('/* Read-only SWD observability;')]
        functions = code[code.index('#if AMR_OTA_UPLOAD_INTEGRATION\nstatic void freeze_gate_rejection'):code.index('static bool emit(')]
        safety = (ROOT/'services/safety/safety_status.c').read_text(encoding='utf-8')
        safety = safety[safety.index('bool amr_safety_status_valid('):]
        task_start = code[code.index('static void task('):code.index('const uint32_t lease_ms=')]
        self.assertIn('first_gate_rejection.valid=false;', task_start)
        prefix = r'''
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ota_stationary.h"
#include "ota_worker.h"
#define CHECK(x) do { if(!(x)){fprintf(stderr,"line %d\n",__LINE__);exit(1);} } while(0)
static struct {void *owner;uint32_t lease_started_ms,lease_limit_ms;} storage;
static amr_ota_worker_t worker;
static struct {uint32_t connection;} amr_ota_tcp_diagnostics;
static uint32_t tick,preempt_ms,reads;
static amr_startup_status_t in_startup;
static state_snapshot_t in_state;
static amr_motor_status_t in_motors[4];
static const amr_ota_speed_limits_t limits={.raw={10,10,20,30},.valid=true};
const amr_ota_speed_limits_t *amr_ota_maintenance_board_speed_limits(void){return &limits;}
uint32_t xTaskGetTickCount(void){return tick;}
void amr_startup_read(amr_startup_status_t *out){*out=in_startup;tick+=preempt_ms;preempt_ms=0;++reads;}
void state_snapshot_read(state_snapshot_t *out){*out=in_state;}
void amr_motor_read_status(amr_motor_role_t role,amr_motor_status_t *out){*out=in_motors[role];}
void amr_critical_enter(void){}
void amr_critical_exit(void){}
'''
        tests = r'''
static void inputs(uint32_t ms)
{
    tick=ms;memset(&in_startup,0,sizeof in_startup);memset(&in_state,0,sizeof in_state);
    memset(in_motors,0,sizeof in_motors);
    in_startup.enabled=in_startup.have_sample=true;in_startup.stamp=ms*1000u;
    in_state.safety.sampled=in_state.safety.io_valid=in_state.safety.estop=true;
    in_state.safety.stamp=ms*1000u;
    for(unsigned i=0;i<4;i++){
        amr_motor_status_t *m=&in_motors[i];
        m->online=m->sw_seen=m->fb_seen=m->target_cmd_seen=true;
        m->last_alive=m->last_sw=m->last_fb=m->last_target_cmd=ms*1000u;
    }
}
static void boot(void)
{
    started=tracking=cached=have_cache=false;cache_ms=previous_ms=healthy_ms=0;
    /* Equivalent to the explicit task startup clear, including retained CCM. */
    first_gate_rejection.valid=false;storage.owner=NULL;reads=0;
}
static void qualify(uint32_t start)
{
    for(unsigned i=0;i<=1000;i+=100){inputs(start+i);CHECK(safety_gate(NULL)==(i==1000));}
    CHECK(!first_gate_rejection.valid);
}
int main(void)
{
    boot();inputs(0);in_startup.have_sample=false;CHECK(!safety_gate(NULL));
    CHECK(!first_gate_rejection.valid); /* ordinary boot rejection not consumed */
    boot();qualify(0);storage.owner=(void *)(uintptr_t)1;
    inputs(1001);in_motors[2].velocity=-21;CHECK(!safety_gate(NULL));
    CHECK(first_gate_rejection.valid&&first_gate_rejection.branch==1);
    CHECK(first_gate_rejection.version==2&&first_gate_rejection.evaluation.result.reason==AMR_OTA_STILL_TPDO_NONZERO);
    CHECK(first_gate_rejection.speed_limits.raw[2]==20&&first_gate_rejection.speed_limits.valid);
    CHECK(first_gate_rejection.evaluation.result.axis==2&&first_gate_rejection.motors[2].velocity==-21);
    CHECK(first_gate_rejection.evaluation.now_us==1001000&&first_gate_rejection.owner==1);
    uint8_t frozen[sizeof first_gate_rejection];memcpy(frozen,(const void *)&first_gate_rejection,sizeof frozen);
    for(unsigned i=1101;i<=2101;i+=100){inputs(i);CHECK(safety_gate(NULL)==(i==2101));}
    inputs(2201);in_state.safety.estop=false;CHECK(!safety_gate(NULL));
    CHECK(!memcmp(frozen,(const void *)&first_gate_rejection,sizeof frozen));
    /* Cached refusal retains its original source reason and source snapshot. */
    boot();inputs(0);in_state.safety.estop=false;CHECK(!safety_gate(NULL));
    unsigned before=reads;storage.owner=(void *)(uintptr_t)2;
    in_state.safety.estop=true;CHECK(!safety_gate(NULL));CHECK(reads==before);
    CHECK(first_gate_rejection.branch==3&&first_gate_rejection.evaluation.result.reason==AMR_OTA_STILL_ESTOP);
    CHECK(!first_gate_rejection.safety.estop&&first_gate_rejection.called_ms==0);
    /* >100ms between safe evaluations restarts the original 1s qualification. */
    boot();qualify(0);storage.owner=(void *)(uintptr_t)3;inputs(1101);CHECK(!safety_gate(NULL));
    CHECK(first_gate_rejection.branch==2&&first_gate_rejection.evaluation.result.reason==AMR_OTA_STILL_OK);
    CHECK(first_gate_rejection.evaluation.previous_ms==1000&&first_gate_rejection.healthy_ms==1101);
    /* Preemption during reads: preserve both original ms and post-read now. */
    boot();qualify(0);storage.owner=(void *)(uintptr_t)4;inputs(1001);preempt_ms=40;
    CHECK(!safety_gate(NULL));CHECK(first_gate_rejection.branch==1);
    CHECK(first_gate_rejection.evaluation.result.reason==AMR_OTA_STILL_SUPERVISOR_STALE);
    CHECK(first_gate_rejection.called_ms==1001&&first_gate_rejection.evaluation.now_us==1041000);
    CHECK(first_gate_rejection.startup.stamp==1001000);
    /* Stable interval crosses uint32 ms wrap without changing acceptance. */
    boot();qualify(UINT32_MAX-500);CHECK(!first_gate_rejection.valid);
    inputs(500);storage.owner=(void *)(uintptr_t)5;in_motors[1].target_cmd=1;
    CHECK(!safety_gate(NULL));CHECK(first_gate_rejection.evaluation.result.reason==AMR_OTA_STILL_TARGET_NONZERO);
    puts("actual TCP gate: owned-only first capture, cache, qualifier, preemption inputs, wrap and immutable publication passed");
    return 0;
}
'''
        with tempfile.TemporaryDirectory() as folder:
            src = Path(folder)/'gate.c'; exe = Path(folder)/'gate.exe'
            src.write_text(prefix+safety+globals_+functions+tests, encoding='utf-8')
            result = subprocess.run([GCC, '-std=c11', '-Wall', '-Wextra', '-Werror', '-Wpedantic',
                '-ffunction-sections', '-fdata-sections', '-Wl,--gc-sections',
                '-DAMR_OTA_UPLOAD_INTEGRATION=1', '-DAMR_OTA_QUERY_INTEGRATION=0',
                '-I'+str(ROOT/'interfaces'), str(src),
                str(ROOT/'services/update/ota_stationary.c'),
                str(ROOT/'services/diagnostics/firmware_diagnostics.c'), '-o', str(exe)],
                capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            result = subprocess.run([str(exe)], capture_output=True, text=True, timeout=10)
            self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == '__main__':
    unittest.main()
