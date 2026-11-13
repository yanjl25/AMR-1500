"""Bind the generated archive to exact message/meta inputs and verify every ARM object."""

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
import io
import json
from pathlib import Path
import re
import xml.etree.ElementTree as ET
from elftools.elf.elffile import ELFFile


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def inspect_archive(path):
    data = path.read_bytes()
    if data[:8] != b'!<arch>\n':
        raise ValueError('Expected a regular GNU ar archive')
    offset, count, compilers = 8, 0, set()
    while offset < len(data):
        header = data[offset:offset+60]
        if len(header) != 60 or header[58:] != b'`\n':
            raise ValueError('Truncated archive header')
        size = int(header[48:58])
        body = data[offset+60:offset+60+size]
        offset += 60+size+(size % 2)
        if len(body) != size:
            raise ValueError('Truncated archive member')
        if not body.startswith(b'\x7fELF'):
            continue  # GNU name/symbol tables
        elf = ELFFile(io.BytesIO(body))
        if elf.header['e_machine'] != 'EM_ARM' or elf.elfclass != 32 or not elf.little_endian:
            raise ValueError('Archive contains a non-ARM32 little-endian ELF')
        section = elf.get_section_by_name('.ARM.attributes')
        attrs = {}
        if section:
            for group in section.iter_subsections():
                for subgroup in group.iter_subsubsections():
                    attrs.update((item.tag, item.value) for item in subgroup.iter_attributes())
        observed = tuple(attrs.get(key) for key in ['TAG_CPU_ARCH', 'TAG_THUMB_ISA_USE', 'TAG_FP_ARCH', 'TAG_ABI_VFP_ARGS'])
        if observed != (13, 2, 6, 1):
            raise ValueError(f'Archive object ABI is not v7E-M/Thumb2/FPv4 hard-float: {observed}')
        comment = elf.get_section_by_name('.comment')
        if comment:
            compilers.update(x.decode('utf-8', 'replace') for x in comment.data().split(b'\0') if x)
        count += 1
    if not count:
        raise ValueError('No ELF objects in archive')
    return count, sorted(compilers)


def inspect_liveliness(lib_dir, meta_path):
    """Record generated client configuration, rejecting a stale SDK header."""
    config = (lib_dir/'include/uxr/client/config.h').read_text(encoding='utf-8')
    enabled = bool(re.search(r'^#define\s+UCLIENT_HARD_LIVELINESS_CHECK\s*$', config, re.M))
    args = json.loads(meta_path.read_text(encoding='utf-8'))['names']['microxrcedds_client']['cmake-args']
    requested = next((arg.split('=', 1)[1] for arg in reversed(args)
                      if arg.startswith('-DUCLIENT_HARD_LIVELINESS_CHECK=')), None)
    if requested is not None and enabled != (requested.upper() in ('ON', 'TRUE', '1')):
        raise ValueError('Generated hard liveliness configuration does not match colcon meta')
    timeout = re.search(r'^#define\s+UXR_CONFIG_HARD_LIVELINESS_CHECK_TIMEOUT_STR\s+"(\d+)"', config, re.M)
    actual_timeout = int(timeout.group(1)) if enabled and timeout else None
    requested_timeout = next((int(arg.split('=', 1)[1]) for arg in reversed(args)
                              if arg.startswith('-DUCLIENT_HARD_LIVELINESS_CHECK_TIMEOUT=')), None)
    if enabled and (actual_timeout is None or
                    (requested_timeout is not None and actual_timeout != requested_timeout)):
        raise ValueError('Generated hard liveliness timeout does not match colcon meta')
    return {'enabled': enabled, 'timeout_ms': actual_timeout}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--lib-dir', type=Path, required=True)
    parser.add_argument('--meta', type=Path, required=True)
    args = parser.parse_args()
    root = _AMR_TOOLS_DIR.parent
    package = root/'ros_msgs/amr_msgs'
    version = ET.parse(package/'package.xml').findtext('version')
    names = re.findall(r'"(msg/[^"\n]+\.msg)"', (package/'CMakeLists.txt').read_text(encoding='utf-8'))
    count, compilers = inspect_archive(args.lib_dir/'libmicroros.a')
    liveliness = inspect_liveliness(args.lib_dir, args.meta)
    manifest = {'interface_version': 401 if version == '0.4.1' else 0, 'package_version': version,
                'message_files': {name: sha(package/name) for name in names},
                'meta_sha256': sha(args.meta), 'library_sha256': sha(args.lib_dir/'libmicroros.a'),
                'hard_liveliness_check': liveliness,
                'abi': {'verified_elf_objects': count, 'cpu': 'ARMv7E-M', 'thumb': 2,
                        'fp_arch_attribute': 6, 'vfp_args_attribute': 1}, 'compiler_comments': compilers}
    (args.lib_dir/'interfaces_manifest.json').write_text(json.dumps(manifest, indent=2)+'\n', encoding='utf-8')
    (args.lib_dir/'available_custom_ros2_types').write_text(
        ''.join('amr_msgs/'+Path(name).stem+'\n' for name in names), encoding='utf-8')
    print(f'micro-ROS manifest: {count} ARM hard-float objects, {version}, {len(names)} custom messages PASS')


if __name__ == '__main__':
    main()
