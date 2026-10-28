"""Negative tests: the gate must reject broken coverage and false evidence."""
import copy
import importlib.util
from pathlib import Path
import tempfile
import unittest

spec = importlib.util.spec_from_file_location(
    'traceability', Path(__file__).resolve().parents[1] / 'tools/traceability_check.py')
checker = importlib.util.module_from_spec(spec)
spec.loader.exec_module(checker)


class TraceabilityTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        (self.root / 'app').mkdir()
        (self.root / 'app/a.c').write_text('/* fixture */', encoding='utf-8')
        self.data = {
            'requirements': [{'id': 'REQ-1', 'modules': ['MOD-1'],
                              'tests': ['TC-1'], 'packages': ['WP-1']}],
            'modules': [{'id': 'MOD-1', 'requirements': ['REQ-1'], 'files': ['app/a.c']}],
            'interfaces': [{'id': 'IF-1', 'modules': ['MOD-1']}],
            'tests': [{'id': 'TC-1', 'requirements': ['REQ-1'], 'status': 'not_run'}],
            'packages': [{'id': 'WP-1', 'requirements': ['REQ-1']}],
            'source_roots': ['app'],
            'files': [{'path': 'app/a.c', 'module': 'MOD-1'}],
        }

    def check_bad(self, mutate):
        data = copy.deepcopy(self.data)
        mutate(data)
        self.assertTrue(checker.validate(data, self.root))

    def test_valid(self):
        self.assertEqual(checker.validate(self.data, self.root), [])

    def test_duplicate_id(self):
        self.check_bad(lambda d: d['modules'].append({'id': 'REQ-1'}))

    def test_dangling_reference(self):
        self.check_bad(lambda d: d['requirements'][0]['tests'].append('TC-missing'))

    def test_missing_mapping(self):
        self.check_bad(lambda d: d['requirements'][0].update(tests=[]))

    def test_asymmetric_mapping(self):
        self.check_bad(lambda d: d['modules'][0].update(requirements=[]))

    def test_false_pass(self):
        self.check_bad(lambda d: d['tests'][0].update(status='passed'))

    def test_missing_evidence(self):
        self.check_bad(lambda d: d['tests'][0].update(status='passed', evidence=['missing.log']))

    def test_outside_evidence(self):
        self.check_bad(lambda d: d['tests'][0].update(evidence=['../outside.log']))

    def test_new_source(self):
        (self.root / 'app/new.c').write_text('', encoding='utf-8')
        self.assertTrue(checker.validate(self.data, self.root))

    def test_removed_source(self):
        (self.root / 'app/a.c').unlink()
        self.assertTrue(checker.validate(self.data, self.root))

    def test_cycle(self):
        self.check_bad(lambda d: d['packages'][0].update(packages=['WP-1']))

    def test_missing_registry(self):
        self.check_bad(lambda d: d.update(interfaces=[]))

    def test_file_module_mismatch(self):
        self.check_bad(lambda d: d['modules'][0].update(files=[]))


if __name__ == '__main__':
    unittest.main()
