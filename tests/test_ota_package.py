"""Python packer and C decoder cross-check; offline only."""
import importlib.util
import struct
import subprocess
import sys
import tempfile
import unittest
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('ota_package', ROOT / 'tools/ota_package.py')
package = importlib.util.module_from_spec(spec)
spec.loader.exec_module(package)
C_CHECKER = Path(sys.argv.pop(1)) if len(sys.argv) > 1 else None


class PackageTests(unittest.TestCase):
    def setUp(self):
        self.image = bytearray(512)
        struct.pack_into('<II', self.image, 0, 0x2001FF80, 0x08010101)

    def c_check(self, data, expected):
        if C_CHECKER is None:
            self.fail('C checker executable is required for cross-language verification')
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'test.ota'
            path.write_bytes(data)
            result = subprocess.run([str(C_CHECKER), '--check-package', str(path)], check=False)
            self.assertEqual(result.returncode == 0, expected)

    def test_round_trip(self):
        data = package.build(self.image, 7)
        self.assertEqual(package.inspect(data)['release_version'], 7)
        self.c_check(data, True)

    def test_every_header_byte_and_payload_corruption(self):
        original = package.build(self.image, 7)
        for index in [*range(64), 64, 80, len(original) - 1]:
            data = bytearray(original)
            data[index] ^= 1
            with self.subTest(index=index):
                with self.assertRaises(ValueError):
                    package.inspect(data)
                self.c_check(data, False)

    def test_recomputed_crc_does_not_bypass_contract(self):
        for index in (4, 6, 8, 12, 16, 20, 24, 36, 40):
            data = bytearray(package.build(self.image, 7))
            data[index] ^= 1
            struct.pack_into('<I', data, 60, zlib.crc32(data[:60]))
            with self.assertRaises(ValueError):
                package.inspect(data)
            self.c_check(data, False)

    def test_legacy_bin_and_invalid_vectors(self):
        for sp, reset in ((0x2001FF80, 0x08000101), (0x20020004, 0x08010101),
                          (0x2001FF80, 0x08010201), (0x2001FF80, 0x08010100)):
            struct.pack_into('<II', self.image, 0, sp, reset)
            with self.assertRaises(ValueError):
                package.build(self.image, 7)

    def test_length_and_capacity(self):
        data = package.build(self.image, 7)
        for invalid in (data[:20], data[:-1], data + b'\0'):
            with self.assertRaises(ValueError):
                package.inspect(invalid)
            self.c_check(invalid, False)
        for invalid in (self.image[:511], self.image + bytes(package.APP_SIZE)):
            with self.assertRaises(ValueError):
                package.build(invalid, 7)

    def test_abi1_and_old_stack_are_rejected(self):
        data = bytearray(package.build(self.image, 7))
        struct.pack_into('<I', data, 12, 1)
        struct.pack_into('<I', data, 60, zlib.crc32(data[:60]))
        with self.assertRaises(ValueError):
            package.inspect(data)
        self.c_check(data, False)
        struct.pack_into('<I', self.image, 0, 0x20020000)
        with self.assertRaises(ValueError):
            package.build(self.image, 7)

    def test_cli_requires_lab_and_exclusive_output(self):
        with tempfile.TemporaryDirectory() as directory:
            image = Path(directory) / 'app.bin'
            out = Path(directory) / 'test.ota'
            image.write_bytes(self.image)
            cmd = [sys.executable, str(ROOT / 'tools/ota_package.py'), 'build',
                   str(image), str(out), '--version', '7']
            self.assertNotEqual(subprocess.run(cmd, capture_output=True).returncode, 0)
            self.assertEqual(subprocess.run(cmd + ['--unsigned-lab'], capture_output=True).returncode, 0)
            before = out.read_bytes()
            self.assertNotEqual(subprocess.run(cmd + ['--unsigned-lab'], capture_output=True).returncode, 0)
            self.assertEqual(out.read_bytes(), before)


if __name__ == '__main__':
    unittest.main()
