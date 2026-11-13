"""Tool migration preserves commands, imports, roots, source identity and exports."""
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
import tool_catalog


class ToolLayoutTests(unittest.TestCase):
    def test_mapping_has_one_implementation_and_old_entries_exist(self):
        rows=tool_catalog.catalog();self.assertEqual(len({r['entry'] for r in rows}),len(rows))
        self.assertEqual(len({r['implementation'] for r in rows}),len(rows))
        for row in rows:
            if row['layout']!='grouped':self.assertTrue((ROOT/'tools'/row['entry']).is_file())
            source=ROOT/'tools'/row['implementation'];self.assertTrue(source.is_file())
            if row['layout']=='compatibility':
                self.assertIn(repr(row['implementation']),(ROOT/'tools'/row['entry']).read_text(encoding='utf-8'))
                self.assertNotEqual(source,ROOT/'tools'/row['entry'])
            elif row['layout']!='grouped':self.assertEqual(source,ROOT/'tools'/row['entry'])
        controls={'_tool_entry.py','tool_catalog.py'}
        root_scripts={p.name for p in (ROOT/'tools').iterdir() if p.is_file() and p.suffix in ('.py','.ps1','.sh','.xml')}
        self.assertEqual(root_scripts,{r['entry'] for r in rows if r['layout']!='grouped'}|controls)

    def test_old_and_grouped_help_work_from_an_unrelated_cwd(self):
        with tempfile.TemporaryDirectory() as directory:
            for name in ('ota_flash.py','ota_migration.py','check_ota_layout.py','history_replay.py','deploy_history.py',
                         'amr_velocity_test.py','amr_rx_timeout_test.py'):
                row=next(r for r in tool_catalog.catalog() if r['entry']==name)
                outputs=[]
                for relative in (row['entry'],row['implementation']):
                    p=subprocess.run([sys.executable,str(ROOT/'tools'/relative),'--help'],cwd=directory,capture_output=True)
                    self.assertEqual(p.returncode,0,p.stderr);self.assertTrue(p.stdout);outputs.append(p.stdout)
                self.assertEqual(outputs[0],outputs[1])

    def test_importlib_globals_source_file_and_project_root(self):
        spec=importlib.util.spec_from_file_location('layout_probe',ROOT/'tools/traceability_check.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        self.assertEqual(Path(module.__file__),ROOT/'tools/build/traceability_check.py')
        self.assertIs(module.validate.__globals__,module.__dict__)
        import package_rk_msgs
        self.assertEqual(package_rk_msgs.ROOT,ROOT)

    def test_standalone_ota_export_has_real_sources_and_no_repo_imports(self):
        with tempfile.TemporaryDirectory() as directory:
            out=Path(directory)/'export';report=tool_catalog.export_tools(['ota_pc.py'],out)
            self.assertTrue({'ota_pc.py','ota_tcp.py','ota_package.py'}<=report['files'].keys())
            self.assertNotIn('_tool_entry.py',report['files'])
            env=dict(os.environ);env.pop('PYTHONPATH',None)
            p=subprocess.run([sys.executable,'-S',str(out/'ota_pc.py'),'--help'],cwd=directory,env=env,capture_output=True)
            self.assertEqual(p.returncode,0,p.stderr)
            with self.assertRaises(ValueError):tool_catalog.export_tools(['ota_pc.py'],out)
            with self.assertRaises(ValueError):tool_catalog.export_tools(['missing.py'],Path(directory)/'bad')
        _,external=tool_catalog.dependency_closure(['history_replay.py'])
        self.assertIn('rk3576',external)


if __name__=='__main__':unittest.main()
