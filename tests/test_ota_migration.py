"""Offline synthetic package tests. Real ARM ELF integration is recorded separately."""
import hashlib
import json
import os
import struct
import subprocess
import sys
import tempfile
import unittest
import zipfile
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
import ota_migration as migration

C_CHECKER = Path(sys.argv.pop(1)) if len(sys.argv) > 1 else None


def image(base):
    data = bytearray(512)
    struct.pack_into('<II', data, 0, 0x2001FF80, base + 257)
    return bytes(data)


class MigrationTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.boot = image(0x08000000)
        self.app = image(0x08010000)

    def test_seeds_cross_check_with_c_decoder(self):
        data = migration.migration_images(self.boot, self.app, 0xAABBCCDD)
        self.assertEqual(len(data['merged']), 524288)
        self.assertEqual(data['merged'][:512], self.boot)
        self.assertEqual(data['merged'][512:65536], b'\xff' * (65536 - 512))
        self.assertEqual(data['merged'][65536:66048], self.app)
        self.assertEqual(len(data['metadata']), 8192)
        seed, app = self.root / 'seed.bin', self.root / 'app.bin'
        seed.write_bytes(data['metadata'])
        app.write_bytes(self.app)
        self.assertIsNotNone(C_CHECKER)
        cmd = [str(C_CHECKER), '--check-seed', str(seed), str(app)]
        self.assertEqual(subprocess.run(cmd).returncode, 0)
        broken = bytearray(data['metadata'])
        broken[4096 + 28] ^= 1
        seed.write_bytes(broken)
        self.assertNotEqual(subprocess.run(cmd).returncode, 0)

    def test_image_limits_and_old_stack(self):
        for bad in (b'\0' * 511, self.boot + b'\0' * 65536):
            with self.assertRaises(ValueError):
                migration.migration_images(bad, self.app, 1)
        bad = bytearray(self.app)
        struct.pack_into('<I', bad, 0, 0x20020000)
        for app in (bytes(bad), self.app + bytes(448 * 1024)):
            with self.assertRaises(ValueError):
                migration.migration_images(self.boot, app, 1)
        for version in (-1, 0x100000000):
            with self.assertRaises(ValueError):
                migration.migration_images(self.boot, self.app, version)

    def rescue_args(self):
        a, b = self.root / 'a.bin', self.root / 'b.bin'
        a.write_bytes(b'\x55' * 524288)
        b.write_bytes(a.read_bytes())
        return SimpleNamespace(first=a, second=b, output=self.root / 'rescue', flash_kib=512,
            board_id='SYNTHETIC-NOT-A-VEHICLE', capture_id='UNIT-TEST-ONLY', nor_first=None, nor_second=None)

    def test_rescue_pair_scope_and_damage(self):
        args = self.rescue_args()
        result = migration.rescue(args)
        self.assertFalse(result['deployment_ready'])
        info = json.loads((args.output / migration.MANIFEST).read_text(encoding='utf-8'))
        self.assertTrue(info['no_device_identity_or_capture_time_attestation'])
        self.assertFalse(info['nor_pair_compared'])
        with self.assertRaises(FileExistsError):
            migration.rescue(args)
        (args.output / 'internal-read-a.bin').write_bytes(bytes(524288))
        with self.assertRaises(ValueError):
            migration.verify(args.output)

    def test_rescue_mismatch_alias_capacity_and_missing_nor(self):
        args = self.rescue_args()
        args.second = args.first
        with self.assertRaises(ValueError):
            migration.rescue(args)
        args = self.rescue_args()
        alias = self.root / 'alias.bin'
        os.link(args.first, alias)
        args.second = alias
        with self.assertRaises(ValueError):
            migration.rescue(args)
        args = self.rescue_args()
        args.flash_kib = 1024
        with self.assertRaises(ValueError):
            migration.rescue(args)
        args.flash_kib = 512
        args.second.write_bytes(bytes(524288))
        with self.assertRaises(ValueError):
            migration.rescue(args)
        args = self.rescue_args()
        args.nor_first = args.first
        with self.assertRaises(ValueError):
            migration.rescue(args)
        self.assertFalse(args.output.exists())

    def test_manifest_cannot_claim_verified_restore_or_escape_paths(self):
        args = self.rescue_args()
        migration.rescue(args)
        path = args.output / migration.MANIFEST
        info = json.loads(path.read_text(encoding='utf-8'))
        for key in ('deployment_ready', 'hardware_restore_verified'):
            bad = dict(info)
            bad[key] = True
            path.write_text(json.dumps(bad), encoding='utf-8')
            with self.assertRaises(ValueError):
                migration.verify(args.output)
        info['files']['../escape.bin'] = '0' * 64
        path.write_text(json.dumps(info), encoding='utf-8')
        with self.assertRaises(ValueError):
            migration.verify(args.output)

    def source_sdk(self):
        sdk = self.root / 'sdk'
        sdk.mkdir()
        (sdk / 'include').mkdir()
        (sdk / 'libmicroros.a').write_bytes(b'SYNTHETIC-LIBRARY')
        message, meta = b'SYNTHETIC-MSG', b'SYNTHETIC-META'
        digest = lambda data: hashlib.sha256(data).hexdigest()
        info = dict(interface_version=401, package_version='0.4.1', library_sha256=digest(b'SYNTHETIC-LIBRARY'),
            message_files={'msg/Example.msg': digest(message)}, meta_sha256=digest(meta))
        (sdk / 'interfaces_manifest.json').write_text(json.dumps(info), encoding='utf-8')
        pin=dict(library_sha256=info['library_sha256'],sdk_inventory_sha256=hashlib.sha256(
            json.dumps(migration.files(sdk),ensure_ascii=False,sort_keys=True,separators=(',',':')).encode('utf-8')).hexdigest())
        source = self.root / 'source.zip'
        with zipfile.ZipFile(source, 'w') as archive:
            archive.writestr('cmake/ota-migration-baseline.cmake', b'SYNTHETIC-CONFIG')
            archive.writestr('ros_msgs/amr_msgs/msg/Example.msg', message)
            archive.writestr('microros/colcon-velocity-topics.meta', meta)
            archive.writestr('docs/ota/基线配置.json',json.dumps(pin))
        return source, sdk

    def test_sdk_and_source_mismatch(self):
        source, sdk = self.source_sdk()
        migration.check_source_sdk(source, sdk)
        (sdk / 'libmicroros.a').write_bytes(b'CHANGED')
        with self.assertRaises(ValueError):
            migration.check_source_sdk(source, sdk)
        for name in ('../outside', '/absolute', 'C:/drive', 'a\\b', 'a//b', 'a/./b'):
            self.assertFalse(migration.safe_name(name))

    def test_restored_sdk_verifies_without_original_baseline_directory(self):
        source, sdk = self.source_sdk()
        (sdk/'include/synthetic.h').write_bytes(b'SYNTHETIC-HEADER')
        bundle=self.root/'portable-baseline'
        (bundle/'依赖').mkdir(parents=True)
        import shutil
        shutil.copytree(sdk,bundle/'依赖/libmicroros')
        (bundle/'SDK文件摘要.json').write_text(json.dumps(migration.files(sdk)),encoding='utf-8')
        work=self.root/'fresh-source'
        for folder in ['tools','docs/ota','ros_msgs/amr_msgs/msg','microros']:(work/folder).mkdir(parents=True,exist_ok=True)
        shutil.copyfile(ROOT/'tools/prepare_ota_workspace.py',work/'tools/prepare_ota_workspace.py')
        manifest=json.loads((sdk/'interfaces_manifest.json').read_text(encoding='utf-8'))
        config=dict(sdk_relative_to_worktree='build/liveliness_20261028/libmicroros',
            package_relative_to_workspace='unavailable-original-computer',
            library_sha256=manifest['library_sha256'],interface_version=401,message_package_version='0.4.1')
        config['sdk_inventory_sha256']=hashlib.sha256(json.dumps(migration.files(sdk),ensure_ascii=False,
            sort_keys=True,separators=(',',':')).encode('utf-8')).hexdigest()
        (work/'docs/ota/基线配置.json').write_text(json.dumps(config),encoding='utf-8')
        with zipfile.ZipFile(source) as archive:
            for name in ['ros_msgs/amr_msgs/msg/Example.msg','microros/colcon-velocity-topics.meta']:
                (work/name).write_bytes(archive.read(name))
        cmd=[sys.executable,str(work/'tools/prepare_ota_workspace.py')]
        result=subprocess.run(cmd+['--baseline-dir',str(bundle)],capture_output=True)
        self.assertEqual(result.returncode,0,result.stderr)
        self.assertTrue((work/'build/ota-sdk-lock.json').is_file())
        bundle.rename(self.root/'baseline-now-unavailable')
        result=subprocess.run(cmd+['--verify-only'],capture_output=True)
        self.assertEqual(result.returncode,0,result.stderr)
        (work/'build/liveliness_20261028/libmicroros/include/synthetic.h').write_bytes(b'CORRUPT')
        self.assertNotEqual(subprocess.run(cmd+['--verify-only'],capture_output=True).returncode,0)
        lock_path=work/'build/ota-sdk-lock.json'
        lock=json.loads(lock_path.read_text(encoding='utf-8'))
        del lock['files']['include/synthetic.h']
        lock_path.write_text(json.dumps(lock),encoding='utf-8')
        self.assertNotEqual(subprocess.run(cmd+['--verify-only'],capture_output=True).returncode,0)

    def test_prepare_file_lifecycle_with_stubbed_elf_validation(self):
        source, sdk = self.source_sdk()
        boot_dir, app_dir = self.root / 'boot', self.root / 'app'
        for directory, prefix, payload in ((boot_dir,'amr_bootloader',self.boot),(app_dir,'amr_firmware',self.app)):
            directory.mkdir()
            for suffix in ('.elf','.hex','.map'):
                (directory / (prefix + suffix)).write_bytes(b'SYNTHETIC-ELF-VALIDATOR-STUB')
            (directory / (prefix + '.bin')).write_bytes(payload)
            for name in ('CMakeCache.txt','source-config-id.txt','compile_commands.json'):
                (directory / name).write_text('SYNTHETIC-INPUT')
        args = SimpleNamespace(boot_dir=boot_dir, app_dir=app_dir, source_archive=source, sdk_dir=sdk,
            objdump=Path('not-executed'), output=self.root/'draft', source_commit='a'*40, version=1, unsigned_lab=True)
        def payload(path, base, end, marker):
            return (self.boot,0x4C414232) if 'boot_policy' in marker else (self.app,0x4D494752)
        with patch.object(migration.check_ota_layout,'check',return_value={'unsigned_lab':True}), patch.object(migration,'elf_payload',side_effect=payload):
            output = args.output
            args.output = sdk / 'nested'
            with self.assertRaises(ValueError):
                migration.prepare(args)
            self.assertFalse(args.output.exists())
            args.output = output
            self.assertEqual(migration.prepare(args)['result'],'PASS')
            self.assertFalse(json.loads((args.output/migration.MANIFEST).read_text(encoding='utf-8'))['deployment_ready'])
            with self.assertRaises(FileExistsError):
                migration.prepare(args)
            (args.output/'nor-metadata.bin').write_bytes(bytes(8192))
            info=json.loads((args.output/migration.MANIFEST).read_text(encoding='utf-8'))
            info['files']=migration.files(args.output)
            (args.output/migration.MANIFEST).write_text(json.dumps(info),encoding='utf-8')
            with self.assertRaises(ValueError):
                migration.verify(args.output)

    def test_wrong_policy_and_bin_mismatch_create_no_output(self):
        args=SimpleNamespace(boot_dir=self.root/'boot',app_dir=self.root/'app',objdump=Path('unused'),
            unsigned_lab=True,source_commit='a'*40,output=self.root/'output')
        with patch.object(migration.check_ota_layout,'check',return_value={'unsigned_lab':False}):
            with self.assertRaises(ValueError):migration.prepare(args)
        self.assertFalse(args.output.exists())

        args.boot_dir.mkdir();args.app_dir.mkdir()
        (args.boot_dir/'amr_bootloader.bin').write_bytes(b'WRONG')
        (args.app_dir/'amr_firmware.bin').write_bytes(self.app)
        with patch.object(migration.check_ota_layout,'check',return_value={'unsigned_lab':True}), \
             patch.object(migration,'elf_payload',side_effect=[(self.boot,0x4C414232),(self.app,0x4D494752)]):
            with self.assertRaises(ValueError):migration.prepare(args)
        self.assertFalse(args.output.exists())

    def test_query_bundle_requires_marker_and_explicit_policy(self):
        source,sdk=self.source_sdk()
        boot_dir,app_dir=self.root/'query-boot',self.root/'query-app'
        for directory,prefix,payload in [(boot_dir,'amr_bootloader',self.boot),(app_dir,'amr_firmware',self.app)]:
            directory.mkdir()
            for suffix in ['.elf','.hex','.map']:(directory/(prefix+suffix)).write_bytes(b'SYNTHETIC')
            (directory/(prefix+'.bin')).write_bytes(payload)
            for name in ['CMakeCache.txt','source-config-id.txt','compile_commands.json']:(directory/name).write_text('SYNTHETIC')
        args=SimpleNamespace(boot_dir=boot_dir,app_dir=app_dir,source_archive=source,sdk_dir=sdk,
            objdump=Path('not-run'),output=self.root/'query-draft',source_commit='b'*40,
            version=1,unsigned_lab=True,app_policy='query')
        marker=[0x51525931]
        def payload(path,base,end,name):
            if name=='amr_boot_policy_marker':return self.boot,0x4C414232
            if name=='amr_ota_query_policy_marker':return self.app,marker[0]
            if name=='amr_ota_integration_query_marker':return self.app,0x51494E54
            return self.app,0 if args.app_policy=='integration-query' else 0x4D494752
        with patch.object(migration.check_ota_layout,'check',return_value={'unsigned_lab':True}),patch.object(migration,'elf_payload',side_effect=payload):
            marker[0]=0
            with self.assertRaises(ValueError):migration.prepare(args)
            self.assertFalse(args.output.exists())
            marker[0]=0x51525931
            self.assertEqual(migration.prepare(args)['result'],'PASS')
            info=json.loads((args.output/migration.MANIFEST).read_text(encoding='utf-8'))
            self.assertEqual(info['application_policy'],'query')
            self.assertFalse(info['deployment_ready'])
            info['network_reset_allowed']=True
            (args.output/migration.MANIFEST).write_text(json.dumps(info),encoding='utf-8')
            with self.assertRaises(ValueError):migration.verify(args.output)

            args.app_policy='integration-query';args.output=self.root/'integration-draft'
            self.assertEqual(migration.prepare(args)['result'],'PASS')
            info=json.loads((args.output/migration.MANIFEST).read_text(encoding='utf-8'))
            self.assertFalse(info['migration_readonly'])
            self.assertTrue(info['network_query_only'])
            info['application_policy']='query'
            (args.output/migration.MANIFEST).write_text(json.dumps(info),encoding='utf-8')
            with self.assertRaises(ValueError):migration.verify(args.output)


if __name__ == '__main__':
    unittest.main()
