"""Compile the real DIAG dispatch case: ROS profiles must avoid duplicate text IO."""
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[1]
GCC=sys.argv.pop(1)


class DiagDispatchTests(unittest.TestCase):
    def check_profile(self, velocity, expected_prints):
        code=(ROOT/'app/tasks.c').read_text(encoding='utf-8')
        begin=code.index('        case AMR_WD_DIAG:',code.index('static void task_tick('))
        end=code.index('        case AMR_WD_SAFETY:',begin)
        case=code[begin:end]
        source='''#include <stdio.h>
#include <string.h>
#include "watchdog_if.h"
#include "startup_supervisor.h"
#include "state_snapshot.h"
#include "dmx_device.h"
static unsigned ticks,prints;
void diag_tick(void){++ticks;}
amr_time_us_t now_us(void){return 1000000u;}
void amr_startup_read(amr_startup_status_t *s){memset(s,0,sizeof *s);}
void state_snapshot_read(state_snapshot_t *s){memset(s,0,sizeof *s);}
void amr_dmx_default_cfg(amr_dmx_cfg_t *c){memset(c,0,sizeof *c);}
int captured_printf(const char *format,...){(void)format;++prints;return 0;}
#define printf captured_printf
int main(void){for(unsigned i=0;i<2;i++){switch(AMR_WD_DIAG){
'''+case+'''
}}
fprintf(stderr,"ticks=%u prints=%u\\n",ticks,prints);
return !(ticks==2 && prints==EXPECTED_PRINTS);}
'''
        with tempfile.TemporaryDirectory() as tmp:
            src=Path(tmp)/'dispatch.c';exe=Path(tmp)/'dispatch.exe'
            src.write_text(source,encoding='utf-8')
            subprocess.run([GCC,'-std=c11','-Wall','-Wextra','-Werror','-Wpedantic',
                '-I'+str(ROOT/'interfaces'),'-DAMR_ENABLE_STARTUP_SUPERVISOR=1',
                f'-DAMR_ENABLE_VELOCITY_TOPICS={velocity}',f'-DEXPECTED_PRINTS={expected_prints}',
                str(src),'-o',str(exe)],check=True,capture_output=True,text=True)
            result=subprocess.run([str(exe)],capture_output=True,text=True)
            self.assertEqual(result.returncode,0,result.stderr)

    def test_ROS_diag_keeps_tick_without_periodic_text(self):
        self.check_profile(1,0)

    def test_legacy_profile_retains_startup_and_DMX_text(self):
        self.check_profile(0,3)


if __name__=='__main__':unittest.main()
