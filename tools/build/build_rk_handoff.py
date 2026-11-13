"""Freeze a reviewable RK bundle. --finalize adds evidence hashes and ZIP.

No flash, network changes or motion. Never replaces a frozen firmware image.
"""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import argparse
import hashlib
import json
from pathlib import Path
import shutil
import zipfile
from elftools.elf.elffile import ELFFile


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def write(path,data):path.write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')


def main():
    fw=_AMR_TOOLS_DIR.parent
    root=fw.parent
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--build',type=Path,default=fw/'build/rk_integration_20261020')
    p.add_argument('--out',type=Path,default=root/'deliverables/rk-integration-20261020')
    p.add_argument('--finalize',action='store_true')
    p.add_argument('--refresh-hashes',action='store_true',help='Recompute draft checksums without replacing firmware')
    args=p.parse_args()
    if not args.finalize and not args.refresh_hashes and '<version>0.3.0</version>' not in (
        fw/'ros_msgs/amr_msgs/package.xml').read_text(encoding='utf-8'):
        raise SystemExit('此生成器只用于0.3.0历史Action交接；当前源码为0.4.0，禁止把新版SDK混入旧固件包。')
    out=args.out.resolve();build=args.build.resolve()
    assert out.is_relative_to(root.resolve()) and out!=root.resolve()
    if not args.finalize and not args.refresh_hashes:
        assert not out.exists(),'Use a new bundle revision; never overwrite frozen firmware'
        values={}
        for line in (build/'CMakeCache.txt').read_text(encoding='utf-8').splitlines():
            if line.startswith('AMR_') and ':' in line and '=' in line:
                name,typed=line.split(':',1)
                values[name]=typed.split('=',1)[1]
        for key in ['AMR_RK_INTEGRATION','AMR_ENABLE_STARTUP_SUPERVISOR','AMR_STARTUP_IN03_ENABLED',
            'AMR_ENABLE_MICROROS','AMR_ENABLE_BMS_TCP','AMR_ENABLE_LIGHT_CMD',
            'AMR_ENABLE_LIFT_ACTION','AMR_ENABLE_LIFT_ROS_ACTION','AMR_ENABLE_ROTATE_ACTION','AMR_ROTATE_MOTION_ENABLED']:
            assert values[key]=='ON',key
        for key in ['AMR_STARTUP_READONLY','AMR_ROTATE_AUTO_HOME','AMR_ENABLE_SOC_BENCH','AMR_FUNCTION_DEMO']:
            assert values[key]=='OFF',key
        assert all(v=='OFF' for k,v in values.items() if 'BENCH' in k)
        assert values['AMR_MICROROS_AGENT_IP']=='192.168.58.2'
        with (build/'CMakeFiles/amr_firmware.dir/app/microros_task.c.obj').open('rb') as stream:
            symbols=ELFFile(stream).get_section_by_name('.symtab')
            assert symbols.get_symbol_by_name('amr_host_link_receive'),'Chassis callback was compiled out'
        for folder in ['firmware','config','scripts','docs','checks','ros_ws/src','source_reference']:
            (out/folder).mkdir(parents=True,exist_ok=True)
        for extension in ['hex','bin','elf','map']:
            shutil.copy2(build/('amr_firmware.'+extension),out/'firmware'/('amr_firmware.'+extension))
        shutil.copytree(fw/'ros_msgs/amr_msgs',out/'ros_ws/src/amr_msgs')
        for path in (fw/'ros_msgs/amr_msgs').glob('*.md'):
            shutil.copy2(path,out/'docs'/path.name)
        for name in ['env.sh','build_interfaces.sh','start_agent.sh','smoke_check.py','micro_ros_agent@.service']:
            shutil.copy2(fw/'rk3576'/name,out/'scripts'/name)
        shutil.copy2(fw/'rk3576/README.md',out/'README.md')
        shutil.copy2(fw/'tools/fastdds_udp_only.xml',out/'config/fastdds_udp_only.xml')
        shutil.copy2(fw/'cmake/rk-integration.cmake',out/'config/rk-integration.cmake')
        for name in ['lift_vehicle_config.h','rotate_config.h','wheel_odom_config.h','host_command_gate.h']:
            shutil.copy2(fw/'config'/name,out/'config'/name)
        shutil.copy2(build/'CMakeCache.txt',out/'source_reference/CMakeCache.txt')
        (out/'source_reference/source_sha256.json').write_text(json.dumps({
            str(path.relative_to(fw)).replace('\\','/'):sha(path)
            for folder in ['app','control','services','drivers','comm','platform','interfaces','config']
            for path in sorted((fw/folder).rglob('*')) if path.suffix in ['.c','.h']},indent=2)+'\n')
        library=Path(values['AMR_MICROROS_LIB_DIR'])/'libmicroros.a'
        manifest={'bundle_id':'rk-integration-20261020','status':'prepared_pending_bench',
            'ros_distribution':'Humble','interface_package':'amr_msgs 0.3.0',
            'network':{'stm32':'192.168.58.100/24','agent':'192.168.58.2:8888/UDP','bms':'192.168.58.102:1001/TCP'},
            'configuration':values,'velocity_limits':{'linear_mm_s':100,'angular_mrad_s':200,'combined_allowed':True},
            'resources':{'flash_bytes':336284,'sram_bytes':126952,'sram_free_bytes':4120,'ccm_bytes':47500},
            'library_sha256':sha(library),
            'firmware_sha256':{p.name:sha(p) for p in (out/'firmware').iterdir()},
            'field_schema_sha256':{str(p.relative_to(out/'ros_ws/src/amr_msgs')).replace('\\','/'):sha(p)
                for p in (out/'ros_ws/src/amr_msgs').rglob('*') if p.suffix in ['.msg','.action']},
            'scope':'empty raised low-speed integration; floor odometry calibration after handoff',
            'automatic_home':False,'soc_injection':False,'local_reset':'IN03 press/release',
            'verification':{'host_ctest':'49/49 passed','sdk_build':'pending','bench':'pending'}}
        write(out/'manifest.json',manifest)
        shutil.copy2(fw/'build/host_startup_supervisor_20261020/Testing/Temporary/LastTest.log',out/'checks/host-ctest.log')
    else:
        manifest=json.loads((out/'manifest.json').read_text(encoding='utf-8'))
        assert all(sha(out/'firmware'/name)==value for name,value in manifest['firmware_sha256'].items())
        if args.finalize:
            assert manifest['status']=='bench_passed_ready_for_handoff','Bench and physical closeout must be recorded first'
    paths=sorted(p for p in out.rglob('*') if p.is_file() and p.name!='SHA256SUMS')
    (out/'SHA256SUMS').write_text(''.join(sha(path)+'  '+path.relative_to(out).as_posix()+'\n' for path in paths),encoding='utf-8',newline='\n')
    if args.finalize:
        archive=out.with_suffix('.zip')
        assert not archive.exists(),'Refusing to overwrite an existing delivery ZIP'
        with zipfile.ZipFile(archive,'x',compression=zipfile.ZIP_DEFLATED) as z:
            for path in sorted(out.rglob('*')):
                if path.is_file():z.write(path,Path(out.name)/path.relative_to(out))
        print(json.dumps({'archive':str(archive),'sha256':sha(archive)},ensure_ascii=False))
    else:print('Frozen draft bundle: '+str(out))


if __name__=='__main__':main()
