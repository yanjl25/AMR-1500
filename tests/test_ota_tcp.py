"""Loopback TCP -> real C stream parser/download/Boot-stage, never hardware."""
import base64
import hashlib
import json
from pathlib import Path
import socket
import socketserver
import struct
import subprocess
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import ota_package
import ota_tcp as ota
import ota_pc

PEER = sys.argv.pop(1)


def pipe_exact(pipe, size):
    out = bytearray()
    while len(out) < size:
        data = pipe.read(size-len(out))
        if not data:
            raise ConnectionError('C peer exited')
        out.extend(data)
    return bytes(out)


class Peer:
    def __init__(self, maintenance=False):
        self.process = subprocess.Popen([PEER] + (['--maintenance'] if maintenance else []), stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        self.server = socket.socket()
        self.server.bind(('127.0.0.1', 0))
        self.server.listen(2)
        self.server.settimeout(.1)
        self.port = self.server.getsockname()[1]
        self.stop = threading.Event()
        self.drop_stage = False
        self.errors = []
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def feed(self, data):
        # Exercise C incremental parsing independently of Python's TCP reader.
        for offset in range(0, len(data), 7):
            chunk = data[offset:offset+7]
            self.process.stdin.write(struct.pack('<I', len(chunk)) + chunk)
        self.process.stdin.flush()

    def run(self):
        while not self.stop.is_set():
            try:
                conn, _ = self.server.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            self.process.stdin.write(struct.pack('<I', 0xffffffff))
            self.process.stdin.flush()
            with conn:
                conn.settimeout(2)
                try:
                    while not self.stop.is_set():
                        head = ota.exact(conn, 32)
                        size = struct.unpack_from('<H', head, 20)[0]
                        body = ota.exact(conn, size)
                        self.feed(head+body)
                        reply = pipe_exact(self.process.stdout, 32)
                        reply += pipe_exact(self.process.stdout, struct.unpack_from('<H', reply, 20)[0])
                        if self.drop_stage and head[5] == ota.STAGE:
                            self.drop_stage = False
                            break  # committed in real C, reply deliberately lost
                        # Split responses too: client must receive exact lengths.
                        conn.sendall(reply[:11])
                        conn.sendall(reply[11:])
                        if head[5] == ota.EXIT_MAINTENANCE and struct.unpack_from('<I', reply, 32)[0] == 0:
                            break
                except (ConnectionError, socket.timeout, ConnectionResetError, BrokenPipeError):
                    pass
                except Exception as error:
                    self.errors.append(str(error))
            try:
                self.process.stdin.write(struct.pack('<I', 0))
                self.process.stdin.flush()
            except BrokenPipeError:
                return

    def close(self):
        self.stop.set()
        self.server.close()
        self.thread.join(3)
        self.process.stdin.close()
        try:
            self.process.wait(3)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
        if self.process.returncode:
            raise AssertionError(self.process.stderr.read().decode(errors='replace'))
        self.cost = json.loads(self.process.stderr.read().decode())
        if self.errors:
            raise AssertionError(self.errors)
        self.process.stdout.close()
        self.process.stderr.close()


class Interop(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.peer = Peer(getattr(self, 'maintenance', False))
        self.service = ota.UpgradeService(self.temp.name, '127.0.0.1', self.peer.port, True, 2)
        image = bytearray(8192)
        struct.pack_into('<II', image, 0, ota_package.HANDOFF_BASE, ota_package.APP_BASE+257)
        self.package = ota_package.build(bytes(image), 7)
        self.sha = hashlib.sha256(self.package).hexdigest()

    def tearDown(self):
        self.service.close()
        self.peer.close()
        self.temp.cleanup()

    def transfer(self):
        return self.service.execute(dict(command='transfer', package_b64=base64.b64encode(self.package).decode(),
                                         sha256=self.sha, unsigned_lab=True))

    def mutate(self, command, job):
        return self.service.execute(dict(command=command, task=job['task'], sha256=job['sha256']))

    def test_query_only_rejects_changes_before_any_io(self):
        self.service.close()
        self.service = ota.UpgradeService(self.temp.name, '127.0.0.1', self.peer.port,
                                          timeout=2, query_only=True)
        before = sorted(Path(self.temp.name).iterdir())
        with patch.object(self.service, 'connect') as connect, patch.object(self.service, 'load') as load, patch.object(self.service, 'save') as save:
            for command in ('transfer', 'stage', 'abort', 'reboot', 'unknown'):
                with self.assertRaisesRegex(ValueError, 'QUERY-only'):
                    self.service.execute(dict(command=command, unsigned_lab=True,
                        package_b64=base64.b64encode(self.package).decode(), sha256=self.sha))
            connect.assert_not_called();load.assert_not_called();save.assert_not_called()
        self.assertEqual(sorted(Path(self.temp.name).iterdir()), before)
        with self.assertRaises(ValueError):
            ota.UpgradeService(self.temp.name, '127.0.0.1', self.peer.port, True, query_only=True)

    def test_query_only_closes_each_connection_and_reports_same_persistent_state(self):
        self.service.close()
        self.service = ota.UpgradeService(self.temp.name, '127.0.0.1', self.peer.port,
                                          timeout=2, query_only=True)
        for unused in range(3):
            q=self.service.execute(dict(command='query'))
            self.assertEqual(q['persistent_state'],1)
            self.assertIsNone(self.service.device)
            self.assertIsNone(self.service.live_task)
        self.assertFalse(list(Path(self.temp.name).iterdir()))

    def test_complete_explicit_flow(self):
        job = self.transfer()
        self.assertEqual(job['transfer_metrics']['acknowledged_bytes'], 8192)
        self.assertEqual(job['transfer_metrics']['phases']['begin']['requests'], 1)
        self.assertEqual(job['transfer_metrics']['phases']['finish']['requests'], 1)
        self.assertEqual(job['state'], 'verified')
        q = self.service.execute(dict(command='query'))
        self.assertEqual((q['upload_state'], q['persistent_state'], q['received']), (2, 1, 8192))
        self.assertEqual(self.mutate('stage', job)['state'], 'staged')
        self.assertEqual(self.service.execute(dict(command='query'))['persistent_state'], 2)
        self.assertEqual(self.mutate('reboot', job)['state'], 'reboot_acknowledged_not_installation_verified')

    def test_page_aligned_transfer_reduces_real_c_program_calls(self):
        costs = []
        original = ota.upload_blocks
        def legacy(size):
            return ((offset, min(256, size-offset)) for offset in range(0, size, 256))
        for planner in (legacy, original):
            peer = Peer()
            with tempfile.TemporaryDirectory() as spool:
                service = ota.UpgradeService(spool, '127.0.0.1', peer.port, True, 2)
                try:
                    with patch.object(ota, 'upload_blocks', planner):
                        job = service.execute(dict(command='transfer',
                            package_b64=base64.b64encode(self.package).decode(),
                            sha256=self.sha, unsigned_lab=True))
                    self.assertEqual(job['state'], 'verified')
                finally:
                    service.close()
                    peer.close()
                costs.append(peer.cost)
        self.assertEqual(costs[0]['candidate_program_bytes'], costs[1]['candidate_program_bytes'])
        self.assertEqual(costs[0]['candidate_programs'], 65)
        self.assertEqual(costs[1]['candidate_programs'], 34)
        self.assertLess(costs[1]['metadata_read_bytes'], costs[0]['metadata_read_bytes'])
        print('real C cost comparison:', costs)

    def test_page_plan_boundaries_and_maximum_size(self):
        for size in (1, 63, 64, 191, 192, 193, 255, 256, 257, 8192, ota_package.APP_SIZE):
            blocks = list(ota.upload_blocks(size))
            self.assertEqual(blocks[0], (0, min(192, size)))
            end = 0
            for offset, length in blocks:
                self.assertEqual(offset, end)
                self.assertTrue(1 <= length <= 256)
                self.assertLessEqual((64+offset) % 256 + length, 256)
                end += length
            self.assertEqual(end, size)
        for size in (0, -1, ota_package.APP_SIZE+1):
            with self.assertRaises(ValueError):
                list(ota.upload_blocks(size))

    def test_failure_keeps_timings_and_only_acknowledged_progress(self):
        original = ota.Device.request
        def interrupted(device, op, *args, **kwargs):
            if op == ota.DATA and len(args) > 1 and args[1] > 0:
                raise ConnectionError('injected interruption before second DATA')
            return original(device, op, *args, **kwargs)
        with patch.object(ota.Device, 'request', interrupted):
            with self.assertRaisesRegex(ValueError, 'Transfer stopped'):
                self.transfer()
        jobs = list(Path(self.temp.name).glob('*.json'))
        self.assertEqual(len(jobs), 1)
        job = json.loads(jobs[0].read_text())
        self.assertEqual(job['state'], 'transfer_failed_no_resume')
        self.assertEqual(job['transfer_metrics']['acknowledged_bytes'], 192)
        self.assertEqual(job['transfer_metrics']['phases']['data']['requests'], 2)
        self.assertNotIn('finish', job['transfer_metrics']['phases'])
        self.assertIsNone(self.service.device)

    def test_abort_and_fresh_upload(self):
        job = self.transfer()
        self.assertEqual(self.mutate('abort', job)['state'], 'aborted')
        next_job = self.transfer()
        self.assertNotEqual(next_job['task'], job['task'])
        with self.assertRaises(ValueError):
            self.mutate('reboot', next_job)

    def test_lost_stage_reply_reconciles_without_reupload(self):
        job = self.transfer()
        self.peer.drop_stage = True
        with self.assertRaises(ValueError):
            self.mutate('stage', job)
        self.assertEqual(self.service.load(job['task'])['state'], 'stage_uncertain')
        q = self.service.execute(dict(command='query'))
        self.assertEqual(q['persistent_state'], 2)
        with self.assertRaises(ValueError):
            self.mutate('stage', job)
        with self.assertRaises(ValueError):
            self.transfer()
        self.assertEqual(self.mutate('reboot', job)['state'], 'reboot_acknowledged_not_installation_verified')

    def test_service_restart_does_not_resume_verified_session(self):
        job = self.transfer()
        self.service.close()
        self.service = ota.UpgradeService(self.temp.name, '127.0.0.1', self.peer.port, True, 2)
        state = self.service.execute(dict(command='status', task=job['task']))
        self.assertFalse(state['live_session'])
        with self.assertRaises(ValueError):
            self.mutate('stage', job)
        fresh = self.transfer()
        self.assertEqual(fresh['state'], 'verified')

    def test_staged_recovery_after_service_restart(self):
        job = self.transfer()
        self.mutate('stage', job)
        self.service.close()
        self.service = ota.UpgradeService(self.temp.name, '127.0.0.1', self.peer.port, True, 2)
        self.assertEqual(self.service.execute(dict(command='query'))['persistent_state'], 2)
        self.assertEqual(self.mutate('reboot', job)['state'], 'reboot_acknowledged_not_installation_verified')

    def test_wrong_hash_unsigned_corrupt_and_path_rejected(self):
        bad = dict(command='transfer', package_b64=base64.b64encode(self.package).decode(), sha256='0'*64, unsigned_lab=True)
        with self.assertRaises(ValueError):
            self.service.execute(bad)
        bad['sha256'] = self.sha
        bad['unsigned_lab'] = False
        with self.assertRaises(ValueError):
            self.service.execute(bad)
        bad['unsigned_lab'] = True
        corrupt = self.package[:-1] + bytes([self.package[-1] ^ 1])
        bad.update(package_b64=base64.b64encode(corrupt).decode(), sha256=hashlib.sha256(corrupt).hexdigest())
        with self.assertRaises(ValueError):
            self.service.execute(bad)
        with self.assertRaises(ValueError):
            self.service.execute(dict(command='status', task='../outside'))
        self.assertEqual(list(Path(self.temp.name).glob('*.pkg')), [])

    def test_one_live_task_and_wrong_activation_hash(self):
        job = self.transfer()
        with self.assertRaises(ValueError):
            self.transfer()
        with self.assertRaises(ValueError):
            self.service.execute(dict(command='stage', task=job['task'], sha256='0'*64))
        self.assertEqual(self.service.execute(dict(command='query'))['persistent_state'], 1)

    def test_control_endpoint_authentication(self):
        with socketserver.TCPServer(('127.0.0.1', 0), ota.ControlHandler) as server:
            server.service, server.token = self.service, 'local-test-token'
            thread = threading.Thread(target=server.serve_forever, daemon=True)
            thread.start()
            port = server.server_address[1]
            try:
                with self.assertRaises(ValueError):
                    ota.control_call(port, 'wrong-token', dict(command='query'), 2)
                q = ota.control_call(port, server.token, dict(command='query'), 2)
                self.assertEqual(q['persistent_state'], 1)
                request = dict(command='transfer', package_b64=base64.b64encode(self.package).decode(),
                               sha256=self.sha, unsigned_lab=True)
                job = ota.control_call(port, server.token, request, 5)
                self.assertEqual(job['state'], 'verified')
            finally:
                server.shutdown()
                thread.join(2)


class MaintenanceInterop(unittest.TestCase):
    maintenance = True
    setUp = Interop.setUp
    tearDown = Interop.tearDown
    transfer = Interop.transfer
    mutate = Interop.mutate

    def test_explicit_enter_upload_abort_exit(self):
        self.assertEqual(self.service.execute(dict(command='query'))['capabilities'], 27)
        entered = self.service.execute(dict(command='enter'))
        self.assertEqual(entered['maintenance_state'], 1)
        job = self.transfer()
        self.assertEqual(job['state'], 'verified')
        query = self.service.execute(dict(command='query'))
        self.assertEqual(query['persistent_state'], 1)  # no metadata registration
        self.assertEqual(query['candidate_bytes'], 0)
        with self.assertRaisesRegex(ValueError, 'abort'):
            self.service.execute(dict(command='exit'))
        # The refused exit closes the link: live data cannot be resumed.
        status = self.service.execute(dict(command='maintenance-status'))
        self.assertEqual(status['maintenance_state'], 2)
        result = self.service.execute(dict(command='exit'))
        self.assertEqual(result['maintenance_state'], 3)
        self.assertEqual(result['recovery_required'], 1)

    def test_no_automatic_enter_or_link_resume(self):
        with self.assertRaisesRegex(ValueError, 'Explicit enter'):
            self.transfer()
        self.assertEqual(self.service.execute(dict(command='maintenance-status'))['maintenance_state'], 0)
        self.service.execute(dict(command='enter'))
        self.service.close()
        status = self.service.execute(dict(command='maintenance-status'))
        self.assertEqual(status['maintenance_state'], 2)
        with self.assertRaises(ValueError):
            self.service.execute(dict(command='enter'))
        self.assertEqual(self.service.execute(dict(command='exit'))['maintenance_state'], 3)

    def test_abort_never_restores_motion(self):
        self.service.execute(dict(command='enter'))
        job = self.transfer()
        self.assertEqual(self.mutate('abort', job)['state'], 'aborted')
        status = self.service.execute(dict(command='maintenance-status'))
        self.assertEqual(status['maintenance_state'], 2)  # close latches FAULT
        self.assertEqual(self.service.execute(dict(command='exit'))['maintenance_state'], 3)

    def test_stage_disabled_and_readonly_service_stays_readonly(self):
        self.service.execute(dict(command='enter'))
        job = self.transfer()
        with self.assertRaisesRegex(ValueError, 'STAGE disabled'):
            self.mutate('stage', job)
        self.assertEqual(self.service.load(job['task'])['state'], 'verified')
        self.assertEqual(self.service.execute(dict(command='query'))['persistent_state'], 1)
        self.assertEqual(self.mutate('abort', job)['state'], 'aborted')
        self.assertEqual(self.service.execute(dict(command='exit'))['maintenance_state'], 3)
        self.service.close()
        self.service = ota.UpgradeService(self.temp.name, '127.0.0.1', self.peer.port, query_only=True)
        with patch.object(self.service, 'connect') as connect:
            for command in ('enter', 'exit', 'maintenance-status', 'transfer'):
                with self.assertRaisesRegex(ValueError, 'QUERY-only'):
                    self.service.execute(dict(command=command))
            connect.assert_not_called()


class TimeoutContractTests(unittest.TestCase):
    def test_PC_events_record_failure_once_and_refuse_replay(self):
        with tempfile.TemporaryDirectory() as root:
            events=Path(root)/'events.jsonl'
            argv=['ota_pc.py','--rk','neardi@192.168.2.65','query','--events',str(events)]
            with patch.object(sys,'argv',argv), patch.object(ota_pc.subprocess,'run',return_value=subprocess.CompletedProcess([],1)) as run:
                with self.assertRaises(SystemExit) as caught:ota_pc.main()
                self.assertEqual(caught.exception.code,1)
                self.assertEqual([x['event'] for x in map(json.loads,events.read_text().splitlines())],['command_started','command_failed'])
                with self.assertRaises(FileExistsError):ota_pc.main()
                self.assertEqual(run.call_count,1)

    def test_default_device_wait_and_control_wait_are_bounded(self):
        # No real delay: observe the timeout passed to each transport layer.
        from unittest.mock import MagicMock
        sock = MagicMock()
        with patch.object(ota.socket, 'create_connection', return_value=sock) as connect:
            device = ota.Device('target', 8890)
            connect.assert_called_once_with(('target', 8890), 90)
            sock.settimeout.assert_called_once_with(90)
            device.close()
        response = json.dumps(dict(ok=True, result={'state': 'verified'})).encode()
        sock.__enter__.return_value = sock
        sock.recv.side_effect = [struct.pack('<I', len(response)), response]
        with patch.object(ota.socket, 'create_connection', return_value=sock) as connect:
            self.assertEqual(ota.control_call(8891, 'test-token', dict(command='transfer')),
                             {'state': 'verified'})
            connect.assert_called_once_with(('127.0.0.1', 8891), 360)

    def test_transport_timeouts_do_not_retry_or_replay(self):
        with patch.object(ota.socket, 'create_connection', side_effect=TimeoutError) as connect:
            with self.assertRaises(TimeoutError):
                ota.control_call(8891, 'test-token', dict(command='enter'))
            self.assertEqual(connect.call_count, 1)
        with patch.object(sys, 'argv', ['ota_pc.py', '--rk', 'neardi@192.168.2.65', 'query']), \
             patch.object(ota_pc.subprocess, 'run', side_effect=subprocess.TimeoutExpired('ssh', 420)) as run:
            with self.assertRaises(subprocess.TimeoutExpired):
                ota_pc.main()
            self.assertEqual(run.call_count, 1)
            self.assertEqual(run.call_args.kwargs['timeout'], 420)


if __name__ == '__main__':
    unittest.main()
