"""Offline migration/rescue packaging. No programmer, device, network or flash IO.

Outputs are review drafts, never deployment authorization. SHA256 is integrity
checking, not a signature or evidence of the device identity/capture time.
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
import re
import shutil
import struct
import subprocess
import zipfile
import zlib
from pathlib import Path, PurePosixPath

import check_ota_layout
import ota_package

MANIFEST = '交付清单.json'


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def baseline_record(image, version, generation):
    ota_package.check_vectors(image)
    if not 0 <= version <= 0xFFFFFFFF or generation not in (0, 1):
        raise ValueError('Invalid baseline version/generation')
    record = bytearray(128)
    struct.pack_into('<4sHHIII5I', record, 0, b'OTAM', 1, 128, generation, 1, 0,
                     len(image), zlib.crc32(image), version, 401, 0x08010000)
    struct.pack_into('<I4s', record, 120, zlib.crc32(record[:120]), b'CMIT')
    return bytes(record)


def migration_images(boot, image, version):
    if not 512 <= len(boot) <= 65536:
        raise ValueError('Bootloader exceeds reserved 64KiB')
    ota_package.check_vectors(image)
    if struct.unpack_from('<I', boot)[0] != 0x2001FF80:
        raise ValueError('Expected ABI2 Boot stack')
    reset = struct.unpack_from('<I', boot, 4)[0]
    if not reset & 1 or not 0x08000000 <= (reset & ~1) <= 0x08000000 + len(boot) - 2:
        raise ValueError('Invalid Boot reset vector')
    merged = bytearray(b'\xff' * 524288)
    merged[:len(boot)] = boot
    merged[65536:65536 + len(image)] = image
    sectors = [baseline_record(image, version, i) + b'\xff' * (4096 - 128) for i in (0, 1)]
    return dict(merged=bytes(merged), a=sectors[0], b=sectors[1], metadata=b''.join(sectors))


def elf_payload(path, base, end, policy_symbol):
    """Reconstruct objcopy's binary (zero-filled gaps), read retained policy."""
    data = path.read_bytes()
    if data[:7] != b'\x7fELF\x01\x01\x01':
        raise ValueError('Expected ARM ELF32 little endian')
    h = struct.unpack_from('<16sHHIIIIIHHHHHH', data)
    if h[1:3] != (2, 40):
        raise ValueError('Expected ARM executable')
    pieces = []
    for i in range(h[10]):
        p = struct.unpack_from('<8I', data, h[5] + i * h[9])
        if p[0] != 1 or not p[4]:
            continue
        if not base <= p[3] < p[3] + p[4] <= end or p[1] + p[4] > len(data):
            raise ValueError('ELF load segment out of range')
        if any(max(p[3], start) < min(p[3] + p[4], start + len(part)) for start, part in pieces):
            raise ValueError('ELF contains overlapping load segments')
        pieces.append((p[3], data[p[1]:p[1] + p[4]]))
    if not pieces or min(start for start, _ in pieces) != base:
        raise ValueError('ELF has no vectors at required base')
    payload = bytearray(max(start + len(part) for start, part in pieces) - base)
    for start, part in pieces:
        payload[start - base:start - base + len(part)] = part
    sections = [struct.unpack_from('<10I', data, h[6] + i * h[11]) for i in range(h[12])]
    for section in sections:
        if section[1] != 2 or not section[9]:
            continue
        strings = sections[section[6]]
        table = data[strings[4]:strings[4] + strings[5]]
        for pos in range(section[4], section[4] + section[5], section[9]):
            name, address, *_ = struct.unpack_from('<IIIBBH', data, pos)
            if table[name:table.index(0, name)].decode('ascii') == policy_symbol:
                for stored in sections:
                    if stored[1] == 1 and stored[3] <= address <= stored[3] + stored[5] - 4:
                        marker = struct.unpack_from('<I', data, stored[4] + address - stored[3])[0]
                        return bytes(payload), marker
    raise ValueError('Policy marker not present in ELF')


def check_source_sdk(source, sdk):
    info = json.loads((sdk / 'interfaces_manifest.json').read_text(encoding='utf-8'))
    if info['interface_version'] != 401 or info['package_version'] != '0.4.1':
        raise ValueError('SDK version mismatch')
    if sha(sdk / 'libmicroros.a') != info['library_sha256']:
        raise ValueError('SDK library digest mismatch')
    with zipfile.ZipFile(source) as archive:
        names = archive.namelist()
        if len(names) != len(set(name.casefold() for name in names)) or any(not safe_name(name.rstrip('/')) for name in names):
            raise ValueError('Unsafe/ambiguous source archive paths')
        archive.getinfo('cmake/ota-migration-baseline.cmake')
        pin = json.loads(archive.read('docs/ota/基线配置.json'))
        inventory = json.dumps(files(sdk),ensure_ascii=False,sort_keys=True,separators=(',',':')).encode('utf-8')
        if (pin['library_sha256'] != info['library_sha256'] or
                pin['sdk_inventory_sha256'] != hashlib.sha256(inventory).hexdigest()):
            raise ValueError('Source archive and full SDK inventory differ')
        for name, digest in info['message_files'].items():
            if hashlib.sha256(archive.read('ros_msgs/amr_msgs/' + name)).hexdigest() != digest:
                raise ValueError('Source messages differ from SDK')
        if hashlib.sha256(archive.read('microros/colcon-velocity-topics.meta')).hexdigest() != info['meta_sha256']:
            raise ValueError('Source meta differs from SDK')
    return info


def safe_name(name):
    path = PurePosixPath(name)
    return bool(name) and not path.is_absolute() and not any(part in ('','.','..') for part in name.split('/')) and '\\' not in name and ':' not in name


def files(root):
    result = {}
    for path in root.rglob('*'):
        if path.is_symlink():
            raise ValueError('Symlinks are not permitted in handoff bundles')
        if path.is_file() and path != root / MANIFEST:
            result[path.relative_to(root).as_posix()] = sha(path)
    return result


def seal(root, info):
    info.update(format=1, deployment_ready=False, files=files(root))
    (root / MANIFEST).write_text(json.dumps(info, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')


def prepare(args):
    if not args.unsigned_lab or not re.fullmatch('[0-9a-fA-F]{40}', args.source_commit):
        raise ValueError('Explicit lab policy and declared 40-character Git commit required')
    boot_dir, app_dir = args.boot_dir, args.app_dir
    app_policy = getattr(args, 'app_policy', 'migration')
    if app_policy not in ('migration','query','integration-query','integration-upload'):
        raise ValueError('Unknown application policy')
    boot_elf, app_elf = boot_dir / 'amr_bootloader.elf', app_dir / 'amr_firmware.elf'
    boot_layout = check_ota_layout.check(boot_elf, False, args.objdump, boot=True)
    normal_query=app_policy=='integration-query'
    upload=app_policy=='integration-upload'
    normal_motion=normal_query or upload
    app_layout = check_ota_layout.check(app_elf, True, args.objdump, migration=not normal_motion, **({'upload':True} if upload else {'storage':True} if app_policy=='query' else {'integration':True} if normal_query else {}))
    if app_policy in ('query','integration-query') and elf_payload(app_elf,0x08010000,0x08080000,'amr_ota_query_policy_marker')[1]!=0x51525931:
        raise ValueError('QUERY-only application marker required')
    if normal_query and elf_payload(app_elf,0x08010000,0x08080000,'amr_ota_integration_query_marker')[1]!=0x51494E54:
        raise ValueError('Normal integration policy marker required')
    if not boot_layout['unsigned_lab']:
        raise ValueError('This development workflow requires explicit lab Boot, not the unsigned-deny variant')
    boot, policy = elf_payload(boot_elf, 0x08000000, 0x08010000, 'amr_boot_policy_marker')
    image, readonly = elf_payload(app_elf, 0x08010000, 0x08080000, 'amr_ota_migration_readonly_marker')
    if policy != 0x4C414232 or readonly != (0 if normal_motion else 0x4D494752):
        raise ValueError('Wrong Boot/migration policy markers')
    if boot != (boot_dir / 'amr_bootloader.bin').read_bytes() or image != (app_dir / 'amr_firmware.bin').read_bytes():
        raise ValueError('BIN does not match ELF load bytes')
    sdk = check_source_sdk(args.source_archive, args.sdk_dir)
    material = migration_images(boot, image, args.version)
    output_path = args.output.resolve()
    if any(output_path.is_relative_to(directory.resolve()) for directory in (boot_dir, app_dir, args.sdk_dir)):
        raise ValueError('Output must be outside build/SDK input trees')
    required = ['source-config-id.txt','CMakeCache.txt','compile_commands.json']
    for directory, prefix in [(boot_dir,'amr_bootloader'),(app_dir,'amr_firmware')]:
        for file in [prefix + suffix for suffix in ('.elf','.bin','.hex','.map')] + required:
            if not (directory / file).is_file():
                raise ValueError('Incomplete build archive: ' + file)
    if any(path.is_symlink() for path in args.sdk_dir.rglob('*')):
        raise ValueError('SDK symlinks unsupported')
    # Validate all inputs before creating any output. Existing directories fail.
    args.output.mkdir(parents=True, exist_ok=False)
    out = args.output
    (out / 'internal-merged.bin').write_bytes(material['merged'])
    (out / 'nor-metadata.bin').write_bytes(material['metadata'])
    (out / 'metadata-a.bin').write_bytes(material['a'])
    (out / 'metadata-b.bin').write_bytes(material['b'])
    for name, directory, prefix in [('boot', boot_dir, 'amr_bootloader'), ('baseline', app_dir, 'amr_firmware')]:
        target = out / name
        target.mkdir()
        for file in [prefix + '.elf', prefix + '.bin', prefix + '.hex', prefix + '.map',
                     'source-config-id.txt', 'CMakeCache.txt', 'compile_commands.json']:
            shutil.copyfile(directory / file, target / file)
    shutil.copyfile(args.source_archive, out / 'source.zip')
    shutil.copytree(args.sdk_dir, out / '依赖/libmicroros')
    (out / 'SDK文件摘要.json').write_text(json.dumps(files(out / '依赖/libmicroros'),indent=2)+'\n',encoding='utf-8')
    (out / '说明.md').write_text(
        '# 离线迁移草稿\n\n仅包含本地材料，没有烧录入口。内部镜像地址0x08000000、长度512KiB；'
        'NOR种子地址0x700000、长度8KiB。'
        + ('应用为正常联调＋实验维护上传；仅候选区接收/校验，登记与网络重启禁用，维护退出后需新IN03确认。\n\n' if upload else '应用为正常联调，满足本地确认/回零/安全条件后可运动；网络仅QUERY，无升级写入/复位。\n\n' if normal_query else '基线永久禁动，IN03不解除。\n\n') +
        '维护窗口需另取当时独立双读、身份及选项字节记录，完成实板验收后才能迁移。'
        '本包不是生产认证升级包，也不是当前车辆救援件。\n', encoding='utf-8')
    seal(out, dict(kind='migration_draft', boot_abi=2, ros_interface=401,
        source_commit_declared=args.source_commit, provenance='caller-supplied archive/commit; no rebuild attestation',
        baseline_version=args.version, baseline_size=len(image), baseline_crc32=zlib.crc32(image),
        unsigned_lab=True, migration_readonly=not normal_motion, sdk_library_sha256=sdk['library_sha256'],
        boot_layout=boot_layout, baseline_layout=app_layout, hardware_verified=False,
        current_vehicle_rescue_attached=False,application_policy=app_policy,
        network_query_only=app_policy in ('query','integration-query'),network_reset_allowed=False,
        network_upload_allowed=upload,network_stage_allowed=False))
    return verify(out)


def read_pair(first, second, size):
    if first.samefile(second):
        raise ValueError('Independent reads must be distinct files, not aliases')
    if first.stat().st_size != size or second.stat().st_size != size:
        raise ValueError('Readback size differs from declared capacity')
    a, b = first.read_bytes(), second.read_bytes()
    if a != b:
        raise ValueError('Independent readbacks differ')
    return a


def rescue(args):
    if args.flash_kib not in (512, 1024):
        raise ValueError('Declared capacity must be 512 or 1024KiB')
    if not args.board_id.strip() or not args.capture_id.strip():
        raise ValueError('Operator-declared board and capture batch required')
    internal = read_pair(args.first, args.second, args.flash_kib * 1024)
    external = None
    if bool(args.nor_first) != bool(args.nor_second):
        raise ValueError('Both NOR readbacks must be supplied together')
    if args.nor_first:
        external = read_pair(args.nor_first, args.nor_second, 16 * 1024 * 1024)
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output / 'internal-read-a.bin').write_bytes(internal)
    shutil.copyfile(args.second, args.output / 'internal-read-b.bin')
    if external is not None:
        (args.output / 'nor-read-a.bin').write_bytes(external)
        shutil.copyfile(args.nor_second, args.output / 'nor-read-b.bin')
    (args.output / '说明.md').write_text(
        '# 救援采集材料\n\n独立文件比较一致。设备身份、容量与采集时点为操作者声明，工具未接机核实。'
        '旧内部镜像按原0x08000000布局保存，不能直接作为偏移OTA回退镜像。'
        '选项字节、接线、实板恢复及业务交回验收仍需现场记录。\n', encoding='utf-8')
    seal(args.output, dict(kind='rescue_capture', board_id_declared=args.board_id,
        capture_id_declared=args.capture_id, flash_kib_declared=args.flash_kib,
        internal_pair_compared=True, nor_pair_compared=external is not None,
        no_device_identity_or_capture_time_attestation=True, hardware_restore_verified=False,
        source_paths_declared=dict(first=str(args.first.resolve()), second=str(args.second.resolve()))))
    return verify(args.output)


def verify(root):
    info = json.loads((root / MANIFEST).read_text(encoding='utf-8'))
    if info.get('format') != 1 or info.get('deployment_ready') is not False:
        raise ValueError('Unknown format or unsupported deployment-ready claim')
    if not isinstance(info.get('files'), dict) or any(not safe_name(name) for name in info['files']):
        raise ValueError('Unsafe file inventory')
    if files(root) != info['files']:
        raise ValueError('Bundle file inventory/digest mismatch')
    if info['kind'] == 'migration_draft':
        app_policy=info.get('application_policy','migration')
        if app_policy not in ('migration','query','integration-query','integration-upload'):
            raise ValueError('Unknown application policy')
        normal_query=app_policy=='integration-query'
        upload=app_policy=='integration-upload'
        normal_motion=normal_query or upload
        if upload:
            if (elf_payload(root/'baseline/amr_firmware.elf',0x08010000,0x08080000,'amr_ota_upload_policy_marker')[1]!=0x55504C44 or
                    elf_payload(root/'baseline/amr_firmware.elf',0x08010000,0x08080000,'amr_ota_query_policy_marker')[1]!=0 or
                    info.get('network_query_only') is not False or info.get('network_upload_allowed') is not True or
                    info.get('network_stage_allowed') is not False or info.get('network_reset_allowed') is not False or
                    info.get('baseline_layout',{}).get('mode')!='integration_upload_lab'):
                raise ValueError('Maintenance upload policy mismatch')
        if app_policy in ('query','integration-query'):
            _,marker=elf_payload(root/'baseline/amr_firmware.elf',0x08010000,0x08080000,'amr_ota_query_policy_marker')
            if marker!=0x51525931 or info.get('network_query_only') is not True or info.get('network_reset_allowed') is not False:
                raise ValueError('QUERY-only policy mismatch')
        if normal_query and elf_payload(root/'baseline/amr_firmware.elf',0x08010000,0x08080000,'amr_ota_integration_query_marker')[1]!=0x51494E54:
            raise ValueError('Integration policy marker mismatch')
        boot, policy = elf_payload(root / 'boot/amr_bootloader.elf', 0x08000000, 0x08010000, 'amr_boot_policy_marker')
        image, readonly = elf_payload(root / 'baseline/amr_firmware.elf', 0x08010000, 0x08080000, 'amr_ota_migration_readonly_marker')
        if (policy != 0x4C414232 or readonly != (0 if normal_motion else 0x4D494752) or info.get('boot_abi') != 2 or
                info.get('unsigned_lab') is not True or info.get('migration_readonly') is not (not normal_motion) or
                info.get('hardware_verified') is not False):
            raise ValueError('Wrong migration/unsigned/ABI policy')
        if boot != (root / 'boot/amr_bootloader.bin').read_bytes() or image != (root / 'baseline/amr_firmware.bin').read_bytes():
            raise ValueError('ELF/BIN mismatch')
        if len(image) != info['baseline_size'] or zlib.crc32(image) != info['baseline_crc32']:
            raise ValueError('Manifest image identity mismatch')
        material = migration_images(boot, image, info['baseline_version'])
        for name, key in [('internal-merged.bin','merged'),('nor-metadata.bin','metadata'),('metadata-a.bin','a'),('metadata-b.bin','b')]:
            if (root / name).read_bytes() != material[key]:
                raise ValueError('Migration image/metadata semantic mismatch: ' + name)
        sdk = check_source_sdk(root / 'source.zip', root / '依赖/libmicroros')
        if sdk['library_sha256'] != info['sdk_library_sha256']:
            raise ValueError('SDK identity changed')
        if files(root / '依赖/libmicroros') != json.loads((root / 'SDK文件摘要.json').read_text(encoding='utf-8')):
            raise ValueError('SDK recovery inventory mismatch')
    elif info['kind'] == 'rescue_capture':
        if (info.get('internal_pair_compared') is not True or info['flash_kib_declared'] not in (512, 1024) or
                info.get('no_device_identity_or_capture_time_attestation') is not True or
                info.get('hardware_restore_verified') is not False):
            raise ValueError('Invalid rescue scope')
        read_pair(root / 'internal-read-a.bin', root / 'internal-read-b.bin', info['flash_kib_declared'] * 1024)
        if info.get('nor_pair_compared'):
            read_pair(root / 'nor-read-a.bin', root / 'nor-read-b.bin', 16 * 1024 * 1024)
    else:
        raise ValueError('Unknown bundle kind')
    return dict(result='PASS', kind=info['kind'], files_verified=len(info['files']), deployment_ready=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    make = commands.add_parser('prepare')
    for name in ['boot-dir','app-dir','source-archive','sdk-dir','objdump','output']:
        make.add_argument('--' + name, type=Path, required=True)
    make.add_argument('--source-commit', required=True)
    make.add_argument('--version', type=lambda value: int(value, 0), required=True)
    make.add_argument('--unsigned-lab', action='store_true', required=True)
    make.add_argument('--app-policy',choices=['migration','query','integration-query','integration-upload'],default='migration')
    recover = commands.add_parser('rescue')
    for name in ['first','second','output']:
        recover.add_argument('--' + name, type=Path, required=True)
    for name in ['nor-first','nor-second']:
        recover.add_argument('--' + name, type=Path)
    recover.add_argument('--flash-kib', type=int, choices=[512,1024], required=True)
    recover.add_argument('--board-id', required=True)
    recover.add_argument('--capture-id', required=True)
    check = commands.add_parser('verify')
    check.add_argument('directory', type=Path)
    args = parser.parse_args()
    try:
        result = prepare(args) if args.command == 'prepare' else rescue(args) if args.command == 'rescue' else verify(args.directory)
    except (OSError, ValueError, KeyError, IndexError, struct.error, zipfile.BadZipFile, subprocess.CalledProcessError) as error:
        parser.exit(1, f'Offline package rejected: {error}\n')
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
