"""Explicit maintenance SWD migration, sector erase only, verified rescue required.

Writes internal first 512KiB only. Does not write options or external NOR.
Leaves core halted at reset after programming; operator then performs observed
resume separately. --restore writes original first 512KiB instead of OTA.
"""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import argparse,hashlib,json,time
from pathlib import Path
from pyocd.core.helpers import ConnectHelper
from pyocd.core.target import Target
from pyocd.flash.file_programmer import FileProgrammer
from ota_migration import verify
from swd_readonly import probe_exclusive

def read_flash(t,size):
    return b''.join(bytes(t.read_memory_block8(0x08000000+n,min(16384,size-n)))
                    for n in range(0,size,16384))

def main():
    p=argparse.ArgumentParser(description=__doc__)
    for name in ['draft','rescue','out']:p.add_argument('--'+name,type=Path,required=True)
    p.add_argument('--uid',required=True)
    p.add_argument('--restore',action='store_true')
    p.add_argument('--installed-draft',type=Path)
    a=p.parse_args()
    if a.out.exists():raise ValueError('Refuse overwrite')
    if verify(a.draft)['kind']!='migration_draft' or verify(a.rescue)['kind']!='rescue_capture':
        raise ValueError('Wrong bundles')
    original=(a.rescue/'internal-read-a.bin').read_bytes()
    planned=original[:524288] if a.restore else (a.draft/'internal-merged.bin').read_bytes()
    if len(original) not in (524288,1048576) or len(planned)!=524288:
        raise ValueError('Wrong lengths')
    # Recovery payload derived from verified rescue; never alter source artifacts.
    payload=a.out.with_suffix('.payload.bin')
    with payload.open('xb') as f:f.write(planned)
    report=dict(status='started',restore=a.restore,option_writes=False,
        internal_range='0x08000000..0x0807ffff',chip_erase=False,
        planned_sha256=hashlib.sha256(planned).hexdigest())
    try:
        with probe_exclusive('48FE52963630'):
            s=ConnectHelper.session_with_chosen_probe(blocking=False,unique_id='48FE52963630',
                target_override='stm32f407zetx',options=dict(connect_mode='attach',
                resume_on_disconnect=False,auto_unlock=False,reset_type='sysresetreq'))
            if s is None:raise RuntimeError('No probe')
            with s:
                t=s.target
                if bytes(t.read_memory_block8(0x1fff7a10,12)).hex()!=a.uid:
                    raise RuntimeError('Wrong device')
                options=bytes(t.read_memory_block8(0x1fffc000,16))
                current=read_flash(t,len(original))
                expected=original
                if a.installed_draft:
                    if verify(a.installed_draft)['kind']!='migration_draft':raise ValueError('Wrong installed draft')
                    expected=(a.installed_draft/'internal-merged.bin').read_bytes()+original[524288:]
                if not a.restore and current!=expected:raise RuntimeError('Current image differs from explicit expected image')
                if current[524288:]!=original[524288:]:raise RuntimeError('Upper Flash changed')
                debug=t.read32(0xe0042008)
                t.write32(0xe0042008,debug|(1<<12)) # IWDG frozen only while debug-halted.
                t.reset_and_halt(Target.ResetType.SYSRESETREQ)
                report['explicit_preprogram_reset']='SYSRESETREQ then halt'
                report['halted_for_programming']=True
                FileProgrammer(s,chip_erase='sector',smart_flash=False,trust_crc=False).program(str(payload),base_address=0x08000000)
                actual=read_flash(t,len(original))
                if actual!=planned+original[524288:]:raise RuntimeError('Full Flash readback mismatch')
                if bytes(t.read_memory_block8(0x1fffc000,16))!=options:raise RuntimeError('Options changed')
                t.reset_and_halt(Target.ResetType.SYSRESETREQ)
                # Keep IWDG debug-freeze until the separately observed resume.
                report['debug_apb1_fz_before']=debug
                report.update(status='PASS_programmed_verified_left_halted',
                    options_raw=options.hex(),upper_flash_preserved=True,
                    readback_sha256=hashlib.sha256(actual).hexdigest(),running=t.is_running())
                if report['running']:raise RuntimeError('Unexpected running core')
    except BaseException as exc:
        report.update(status='FAILED',error=str(exc));raise
    finally:a.out.write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')

if __name__=='__main__':main()
