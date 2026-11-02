"""Compile-time budgets, not network/hardware capacity verification."""
import subprocess
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
GCC = sys.argv.pop(1)

class Resources(unittest.TestCase):
    def values(self, *defines):
        result = subprocess.run([GCC, '-E', '-dM', '-x', 'c', *defines,
            str(ROOT/'config/lwipopts.h')], check=True, capture_output=True, text=True)
        return {parts[1]:parts[2] for line in result.stdout.splitlines()
                if len(parts:=line.split(maxsplit=2))==3 and parts[0]=='#define'}

    def test_udp_baseline(self):
        v=self.values()
        self.assertEqual((v['LWIP_TCP'],v['MEMP_NUM_TCP_PCB_LISTEN'],v['LWIP_SO_SNDTIMEO']),('0','0','0'))
        self.assertEqual(v['DEFAULT_ACCEPTMBOX_SIZE'],'0')

    def test_bms_baseline(self):
        v=self.values('-DAMR_ENABLE_BMS_TCP=1')
        self.assertEqual((v['MEMP_NUM_TCP_PCB'],v['MEMP_NUM_TCP_PCB_LISTEN'],v['MEMP_NUM_NETCONN']),('4','0','4'))
        self.assertEqual(v['DEFAULT_ACCEPTMBOX_SIZE'],'0')

    def test_reserved(self):
        v=self.values('-DAMR_ENABLE_BMS_TCP=1','-DAMR_OTA_TCP_RESOURCES=1')
        self.assertEqual((v['MEMP_NUM_TCP_PCB'],v['MEMP_NUM_TCP_PCB_LISTEN'],v['MEMP_NUM_NETCONN'],v['LWIP_SO_SNDTIMEO']),('6','1','8','1'))
        self.assertEqual(v['DEFAULT_ACCEPTMBOX_SIZE'],'1')

    def test_invalid_profile_rejected(self):
        with tempfile.TemporaryDirectory() as temp:
            r=subprocess.run(['cmake','-S',str(ROOT),'-B',temp,'-G','Ninja',
                '-DAMR_TARGET=host','-DAMR_OTA_TCP_RESOURCES=ON',f'-DCMAKE_C_COMPILER={GCC}'],capture_output=True,text=True)
            self.assertNotEqual(r.returncode,0)
            self.assertIn('OTA TCP resources require',r.stdout+r.stderr)

if __name__=='__main__':unittest.main()
