"""Archive selection, rechecks, checksum custody and refusal to overwrite."""
import hashlib
import importlib.util
import json
import os
import shutil
import subprocess
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import Mock

spec=importlib.util.spec_from_file_location('storage_catalog',Path(__file__).resolve().parents[1]/'tools/build/storage_catalog.py')
storage=importlib.util.module_from_spec(spec);spec.loader.exec_module(storage)


class StorageTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.ws=Path(self.temp.name)
        (self.ws/'docs').mkdir();self.fw=self.ws/'firmware-ota';self.fw.mkdir()
        (self.fw/'CMakeLists.txt').write_text('');self.build=self.fw/'build';self.build.mkdir()

    def tearDown(self):self.temp.cleanup()

    def old(self,name,body='original'):
        p=self.build/name;p.write_text(body,encoding='utf-8');past=time.time()-3*86400;os.utime(p,(past,past));return p

    def plan(self):return storage.plan_archive(self.ws,active=set())

    def test_references_dependencies_utf16_recent_and_pinned(self):
        self.old('free.log');self.old('used.json');self.old('dependency.log')
        self.old('script.py',"path='dependency.log'")
        self.old('ota-sdk-lock.json');(self.build/'recent.log').write_text('new')
        self.old('unreferenced-rescue-record.json')
        (self.ws/'docs/guide.md').write_text('script.py')
        (self.ws/'docs/keep.ps1').write_text("'USED.JSON'",encoding='utf-16')
        plan=self.plan();self.assertEqual([e['name'] for e in plan['entries']],['free.log'])
        self.assertIn('ota-sdk-lock.json',plan['kept_loose'])
        self.assertIn('unreferenced-rescue-record.json',plan['kept_loose'])

    def test_active_files_kept(self):
        self.old('active.py');p=storage.plan_archive(self.ws,active={'active.py'})
        self.assertEqual(p['entries'],[])

    def test_git_tracked_files_are_kept(self):
        self.old('tracked.log')
        subprocess.run(['git','init','-q',str(self.fw)],check=True)
        subprocess.run(['git','-C',str(self.fw),'add','build/tracked.log'],check=True)
        self.assertEqual(self.plan()['entries'],[])

    def test_windows_lx_reparse_is_not_followed(self):
        path=Mock();path.is_symlink.return_value=False;path.lstat.return_value.st_file_attributes=0x410
        self.assertTrue(storage.linklike(path))

    def test_new_reference_or_modified_source_aborts_before_move(self):
        p=self.old('old.log');plan=self.plan();target=self.ws/'归档/batch'
        (self.ws/'docs/later.md').write_text('old.log')
        with self.assertRaises(RuntimeError):storage.apply_archive(plan,target,True,active=set())
        self.assertTrue(p.exists());self.assertFalse(target.exists())
        (self.ws/'docs/later.md').unlink();p.write_text('modified')
        with self.assertRaises(RuntimeError):storage.apply_archive(plan,target,True,active=set())

    def test_moves_verify_and_restore_without_overwrite(self):
        p=self.old('old.log');expected=storage.sha(p);plan=self.plan();target=self.ws/'归档/batch'
        dry=storage.apply_archive(plan,target,False);self.assertEqual(dry['status'],'plan_only');self.assertTrue(p.exists())
        result=storage.apply_archive(plan,target,True,active=set());manifest=Path(result['manifest'])
        self.assertFalse(p.exists());moved=target/'采集与日志/old.log';self.assertEqual(storage.sha(moved),expected)
        p.write_text('new owner data')
        with self.assertRaises(FileExistsError):storage.restore_archive(manifest,True)
        self.assertEqual(p.read_text(),'new owner data');p.unlink()
        self.assertEqual(storage.restore_archive(manifest,True)['files'],1)
        self.assertEqual(storage.sha(p),expected)
        self.assertEqual(p.stat().st_mtime_ns,plan['entries'][0]['mtime_ns'])

    def test_tampered_archive_refuses_restore(self):
        self.old('old.log');result=storage.apply_archive(self.plan(),self.ws/'归档/batch',True,active=set())
        (self.ws/'归档/batch/采集与日志/old.log').write_text('tampered')
        with self.assertRaises(ValueError):storage.restore_archive(result['manifest'],True)

    def test_restore_recreates_empty_build_directory(self):
        self.old('old.log');result=storage.apply_archive(self.plan(),self.ws/'归档/batch',True,active=set())
        self.build.rmdir();storage.restore_archive(result['manifest'],True)
        self.assertEqual((self.build/'old.log').read_text(),'original')

    def test_explicit_other_workspace_restore_keeps_original_archive(self):
        self.old('old.log');storage.apply_archive(self.plan(),self.ws/'归档/batch',True,active=set())
        with tempfile.TemporaryDirectory() as other:
            copied=Path(other)/'copied';shutil.copytree(self.ws,copied)
            storage.restore_archive(copied/'归档/batch/移动清单.json',True,workspace=copied)
            self.assertEqual((copied/'firmware-ota/build/old.log').read_text(),'original')
            self.assertFalse((self.build/'old.log').exists())
            self.assertTrue((self.ws/'归档/batch/采集与日志/old.log').is_file())

    def test_outside_targets_and_forged_sources_refused(self):
        self.old('old.log');plan=self.plan()
        with self.assertRaises(ValueError):storage.apply_archive(plan,self.ws/'deliverables/batch',True,active=set())
        plan['entries'][0]['source']='../outside.log'
        with self.assertRaises(RuntimeError):storage.apply_archive(plan,self.ws/'归档/batch',True,active=set())

    def test_inventory_distinguishes_checksums_from_unrecognized_schema(self):
        (self.fw/'docs/ota').mkdir(parents=True)
        (self.fw/'docs/ota/基线配置.json').write_text(json.dumps({'sdk_relative_to_worktree':'build/sdk/libmicroros'}))
        sdk=self.build/'sdk/libmicroros';sdk.mkdir(parents=True);(sdk/'library.a').write_bytes(b'library')
        package=self.ws/'deliverables/one';package.mkdir(parents=True);(package/'image.bin').write_bytes(b'image')
        (package/'manifest.json').write_text(json.dumps({'files':{'image.bin':hashlib.sha256(b'image').hexdigest()}}))
        second=self.ws/'deliverables/two';second.mkdir();(second/'manifest.json').write_text('{"status":"prepared"}')
        legacy=self.ws/'deliverables/legacy';(legacy/'firmware').mkdir(parents=True)
        (legacy/'firmware/amr_firmware.bin').write_bytes(b'old')
        (legacy/'manifest.json').write_text(json.dumps({'files':{'amr_firmware.bin':hashlib.sha256(b'old').hexdigest()}}))
        result=storage.inventory(self.ws,verify=True)
        self.assertEqual({m['checksum_status'] for m in result['manifests']},{'PASS','unrecognized_file_map_not_verified'})
        dep=next(r for r in result['directories'] if r['role']=='active_sdk_dependency_keep')
        self.assertEqual(dep['logical_bytes'],len(b'library'))
        record=next(m for m in result['manifests'] if 'legacy/' in m['path'])
        self.assertEqual(record['legacy_firmware_paths'],{'amr_firmware.bin':'firmware/amr_firmware.bin'})


if __name__=='__main__':unittest.main()
