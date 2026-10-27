import ast
import importlib.util
from pathlib import Path
import unittest

TOOL = Path(__file__).resolve().parents[1] / 'tools/amr_debug_monitor.py'
spec = importlib.util.spec_from_file_location('debug_monitor', TOOL)
monitor = importlib.util.module_from_spec(spec)
spec.loader.exec_module(monitor)


class GateTests(unittest.TestCase):
    def test_version_and_build(self):
        gate = monitor.VersionGate(123)
        self.assertFalse(gate.accept(300, 123, 1, 0))
        self.assertFalse(gate.accept(400, 123, 1, 0))
        self.assertFalse(gate.accept(401, 124, 2, 1))
        self.assertTrue(gate.accept(401, 123, 3, 2))
        self.assertTrue(gate.fresh(4.999))
        self.assertFalse(gate.fresh(5))

    def test_freeze_replay_reset_and_wrap(self):
        gate = monitor.VersionGate(123)
        self.assertTrue(gate.accept(401, 123, 100, 0))
        self.assertFalse(gate.accept(401, 123, 100, 1))
        self.assertFalse(gate.accept(401, 123, 1, 2))
        self.assertFalse(gate.fresh(2))
        self.assertTrue(gate.accept(401, 123, 200, 3))
        wrap = monitor.VersionGate(123)
        self.assertTrue(wrap.accept(401, 123, 2**32-1, 0))
        self.assertTrue(wrap.accept(401, 123, 1, 1))

    def test_no_write_capabilities(self):
        tree = ast.parse(TOOL.read_text(encoding='utf-8'))
        calls = {n.func.attr for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)}
        self.assertFalse(calls & {'create_publisher', 'create_client', 'publish', 'call_async', 'send_goal_async'})
        self.assertNotIn('ActionClient', TOOL.read_text(encoding='utf-8'))


if __name__ == '__main__':
    unittest.main()
