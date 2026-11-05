"""Isolated lab OTA service and local control CLI. No ROS/Agent dependencies.

No automatic reconnect/resume/stage/reboot. Current packages are UNSIGNED LAB
ONLY. Bind control to loopback; PC access is over SSH, not an open HTTP API.
"""
import argparse
import base64
import hashlib
import hmac
import json
import os
from pathlib import Path
import secrets
import socket
import socketserver
import struct
import threading
import time
import uuid
import zlib

import ota_package

BEGIN, DATA, FINISH, STAGE, ABORT, QUERY, REBOOT = range(1, 8)
ENTER_MAINTENANCE, EXIT_MAINTENANCE, MAINTENANCE_STATUS = range(8, 11)
MAX_PACKAGE = ota_package.APP_SIZE + 64
MAX_CONTROL = 1024 * 1024
# One target request may erase/read the whole candidate. The control RPC wraps
# the complete 300s lab connection lease, with 60s for service/transport overhead.
DEVICE_TIMEOUT_S = 90
CONTROL_TIMEOUT_S = 360


def upload_blocks(image_size):
    """AU01 body offsets; keep each DATA within one 256-byte NOR page.

    The 64-byte package header occupies the first page. Sending 256 body bytes
    initially would cross that page and split almost every subsequent DATA.
    This changes neither the wire format nor target verification policy.
    """
    if not isinstance(image_size, int) or not 0 < image_size <= ota_package.APP_SIZE:
        raise ValueError('Invalid image size')
    offset = 0
    while offset < image_size:
        length = min(256 - (ota_package.HEADER_SIZE + offset) % 256, image_size - offset)
        yield offset, length
        offset += length


def encode(op, session, sequence=0, offset=0, payload=b'', flags=0):
    if not 1 <= op <= 10 or flags not in (0, 1) or len(payload) > 256:
        raise ValueError('Invalid frame')
    head = struct.pack('<4sBBBBIIIHHI', b'AU01', 1, op, flags, 0, session,
                       sequence, offset, len(payload), 0, zlib.crc32(payload))
    return head + struct.pack('<I', zlib.crc32(head)) + payload


def exact(stream, length):
    out = bytearray()
    while len(out) < length:
        data = stream.recv(length - len(out))
        if not data:
            raise ConnectionError('Connection closed; outcome may be uncertain')
        out.extend(data)
    return bytes(out)


def receive(stream):
    head = exact(stream, 32)
    magic, version, op, flags, reserved, sid, seq, off, size, reserved2, crc = struct.unpack(
        '<4sBBBBIIIHHI', head[:28])
    if (magic != b'AU01' or version != 1 or not 1 <= op <= 10 or flags not in (0, 1)
            or reserved or reserved2 or size > 256 or zlib.crc32(head[:28]) != struct.unpack_from('<I', head, 28)[0]):
        raise ValueError('Invalid response header')
    body = exact(stream, size)
    if zlib.crc32(body) != crc:
        raise ValueError('Invalid response payload CRC')
    return dict(op=op, flags=flags, session=sid, sequence=seq, offset=off, body=body)


class Device:
    def __init__(self, host, port, timeout=DEVICE_TIMEOUT_S):
        self.socket = socket.create_connection((host, port), timeout)
        self.socket.settimeout(timeout)
        self.session = secrets.randbelow(0xffffffff) + 1
        self.sequence = 0

    def close(self):
        self.socket.close()

    def request(self, op, payload=b'', offset=0, sequence=None):
        seq = self.sequence if sequence is None else sequence
        self.socket.sendall(encode(op, self.session, seq, offset, payload))
        frame = receive(self.socket)
        if (frame['flags'] != 1 or frame['op'] != op or frame['session'] != self.session
                or frame['sequence'] != seq or frame['offset'] != 0):
            raise ValueError('Response does not match request')
        body = frame['body']
        if len(body) not in (16, 64):
            raise ValueError('Invalid response length')
        status, state, received, next_sequence = struct.unpack_from('<4I', body)
        if status:
            raise ValueError(f'Device rejected operation {op}: status={status}, state={state}')
        if len(body) != (64 if op in (QUERY, ENTER_MAINTENANCE, EXIT_MAINTENANCE, MAINTENANCE_STATUS) else 16):
            raise ValueError('Wrong operation response length')
        result = dict(upload_state=state, received=received, next_sequence=next_sequence)
        if op == QUERY:
            names = ('persistent_state', 'generation', 'active_version', 'active_crc32',
                     'candidate_version', 'candidate_crc32', 'candidate_bytes', 'interface',
                     'app_base', 'boot_abi', 'board_class', 'capabilities')
            result.update(zip(names, struct.unpack_from('<12I', body, 16)))
        elif op in (ENTER_MAINTENANCE, EXIT_MAINTENANCE, MAINTENANCE_STATUS):
            names = ('maintenance_state', 'reason', 'epoch', 'owner_session', 'eligible',
                     'busy', 'recovery_required', 'last_command_reason', 'accepted', 'rejected',
                     'stamp_ms', 'reserved')
            result.update(zip(names, struct.unpack_from('<12I', body, 16)))
        return result

    def query(self):
        return self.request(QUERY, sequence=0)


class UpgradeService:
    def __init__(self, spool, host, port, unsigned_lab=False, timeout=DEVICE_TIMEOUT_S, query_only=False):
        if query_only and unsigned_lab:
            raise ValueError('query-only and unsigned-lab are mutually exclusive')
        self.spool = Path(spool)
        if self.spool.is_symlink():
            raise ValueError('Spool must not be a symlink')
        self.spool.mkdir(parents=True, exist_ok=True)
        self.host, self.port, self.lab, self.timeout = host, port, unsigned_lab, timeout
        self.query_only = query_only
        self.device = None
        self.live_task = None
        self.lock = threading.Lock()

    def close(self):
        if self.device:
            self.device.close()
        self.device = None
        self.live_task = None

    def connect(self):
        if not self.device:
            self.device = Device(self.host, self.port, self.timeout)
        return self.device

    def save(self, job):
        job['updated_at_ns'] = time.time_ns()
        target = self.spool / (job['task'] + '.json')
        temp = target.with_suffix('.tmp')
        with temp.open('w', encoding='utf-8') as stream:
            json.dump(job, stream, ensure_ascii=False, indent=2)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temp, target)
        if hasattr(os, 'O_DIRECTORY'):
            fd = os.open(self.spool, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(fd)
            finally:
                os.close(fd)

    def load(self, task):
        if not isinstance(task, str) or len(task) != 32 or any(c not in '0123456789abcdef' for c in task):
            raise ValueError('Invalid task ID')
        path = self.spool / (task + '.json')
        if path.is_symlink():
            raise ValueError('Symlink not allowed')
        with path.open(encoding='utf-8') as stream:
            return json.load(stream)

    def match(self, job, query):
        info = job['package']
        return (query['persistent_state'] == 2 and
                query['candidate_version'] == info['release_version'] and
                query['candidate_crc32'] == int(info['image_crc32'], 16) and
                query['candidate_bytes'] == info['image_bytes'] and
                query['interface'] == info['interface_version'] and
                query['app_base'] == int(info['load_address'], 16))

    def compatible(self, query):
        if (query['boot_abi'], query['interface'], query['app_base'], query['board_class']) != (
                ota_package.BOOT_ABI, ota_package.INTERFACE, ota_package.APP_BASE, ota_package.BOARD_CLASS):
            raise ValueError('Device identity/layout incompatible')

    def execute(self, request):
        # Explicit single owner, including across local control clients.
        with self.lock:
            return self._execute(request)

    def _execute(self, request):
        command = request.get('command')
        if self.query_only and command not in ('query', 'status'):
            # Reject before reading packages, writing jobs or opening a socket.
            raise ValueError('QUERY-only service rejects mutating commands')
        if command == 'status':
            job = self.load(request.get('task'))
            return dict(job=job, live_session=(self.live_task == job['task'] and self.device is not None))
        if command == 'query':
            try:
                return self.connect().query()
            except Exception:
                self.close()
                raise
            finally:
                # Do not keep the STM32 maintenance lease between diagnostics.
                if self.query_only:
                    self.close()
        if command in ('enter', 'exit', 'maintenance-status'):
            try:
                dev = self.connect()
                if command == 'maintenance-status':
                    return dev.request(MAINTENANCE_STATUS, sequence=0)
                if command == 'enter':
                    query = dev.query()
                    self.compatible(query)
                    if not query['capabilities'] & 16:
                        raise ValueError('Firmware does not provide explicit maintenance control')
                    return dev.request(ENTER_MAINTENANCE, sequence=0)
                # An EXIT after link loss is explicit recovery, never an upload
                # resume. Owner-session is only a fence, not authentication.
                if self.live_task:
                    raise ValueError('Explicitly abort the live candidate before exit')
                status = dev.request(MAINTENANCE_STATUS, sequence=0)
                if status['maintenance_state'] not in (1, 2) or not status['owner_session']:
                    raise ValueError('No active/fault maintenance owner to exit')
                dev.session = status['owner_session']
                result = dev.request(EXIT_MAINTENANCE, sequence=0)
                self.close()
                return result
            except Exception:
                self.close()
                raise
        if command == 'transfer':
            if not self.lab or request.get('unsigned_lab') is not True:
                raise ValueError('Explicit unsigned-lab enable required at both ends')
            if self.live_task:
                raise ValueError('Existing live task; explicitly abort or stage/reboot first')
            raw = request.get('package_b64', '')
            if not isinstance(raw, str) or len(raw) > ((MAX_PACKAGE + 2) // 3) * 4:
                raise ValueError('Package too large')
            package = base64.b64decode(raw, validate=True)
            info = ota_package.inspect(package)
            sha = hashlib.sha256(package).hexdigest()
            if not hmac.compare_digest(sha, str(request.get('sha256', ''))):
                raise ValueError('Package SHA256 mismatch')
            job = dict(task=uuid.uuid4().hex, sha256=sha, package=info, state='transfer_started')
            with (self.spool / (job['task'] + '.pkg')).open('xb') as stream:
                stream.write(package)
                stream.flush()
                os.fsync(stream.fileno())
            self.save(job)  # Write-ahead, before any device mutation.
            started = time.monotonic()
            job['transfer_metrics'] = dict(phases={}, acknowledged_bytes=0)

            def timed(phase, op, *args, **kwargs):
                began = time.monotonic()
                try:
                    return dev.request(op, *args, **kwargs)
                finally:
                    elapsed = time.monotonic() - began
                    stats = job['transfer_metrics']['phases'].setdefault(
                        phase, dict(requests=0, elapsed_s=0.0, max_request_s=0.0))
                    stats['requests'] += 1
                    stats['elapsed_s'] += elapsed
                    stats['max_request_s'] = max(stats['max_request_s'], elapsed)

            try:
                dev = self.connect()
                query = timed('query', QUERY, sequence=0)
                self.compatible(query)
                if query['persistent_state'] != 1 or not query['capabilities'] & 8:
                    raise ValueError('Device not CONFIRMED or unsigned lab disabled')
                if not query['capabilities'] & 2:
                    raise ValueError('Firmware upload disabled')
                if query['capabilities'] & 16:
                    maintenance = timed('maintenance_status', MAINTENANCE_STATUS, sequence=0)
                    if (maintenance['maintenance_state'] != 1 or not maintenance['eligible'] or
                            maintenance['busy'] or maintenance['owner_session'] != dev.session):
                        raise ValueError('Explicit enter on this live connection required; no automatic enter/resume')
                timed('begin', BEGIN, package[:64], sequence=0)
                for offset, length in upload_blocks(info['image_bytes']):
                    dev.sequence += 1
                    response = timed('data', DATA, package[64+offset:64+offset+length], offset)
                    if response['received'] != offset+length or response['next_sequence'] != dev.sequence+1:
                        raise ValueError('Device progress mismatch')
                    job['transfer_metrics']['acknowledged_bytes'] = response['received']
                response = timed('finish', FINISH)
                if response['upload_state'] != 2 or response['received'] != info['image_bytes']:
                    raise ValueError('FINISH did not verify complete candidate')
                job['state'] = 'verified'
                job['transfer_metrics']['elapsed_s'] = time.monotonic() - started
                self.live_task = job['task']
                self.save(job)
                return job
            except Exception as error:
                job['state'], job['error'] = 'transfer_failed_no_resume', str(error)
                job['transfer_metrics']['elapsed_s'] = time.monotonic() - started
                self.close()
                self.save(job)
                raise ValueError(f"Transfer stopped; task={job['task']}: {error}") from error
        if command not in ('stage', 'reboot', 'abort'):
            raise ValueError('Unknown command')
        job = self.load(request.get('task'))
        if not hmac.compare_digest(job['sha256'], str(request.get('sha256', ''))):
            raise ValueError('Explicit task SHA256 required')
        if command == 'stage' and (self.live_task != job['task'] or job['state'] != 'verified'):
            raise ValueError('No live verified session; query persistent state, do not resume')
        if command == 'abort' and (self.live_task != job['task'] or job['state'] != 'verified'):
            raise ValueError('Only a live uncommitted upload can be aborted')
        if command == 'reboot' and job['state'] not in ('staged', 'stage_uncertain', 'reboot_uncertain'):
            raise ValueError('Task has not been explicitly staged')
        if command == 'stage':
            try:
                query = self.connect().query()
            except Exception:
                self.close()
                raise
            if query['capabilities'] & 16 and not query['capabilities'] & 32:
                raise ValueError('STAGE disabled in this maintenance-upload firmware')
        # Persist uncertainty before mutating persistent state or requesting reset.
        prior_state = job['state']
        job['state'] = {'stage': 'stage_uncertain', 'reboot': 'reboot_uncertain', 'abort': 'abort_pending'}[command]
        self.save(job)
        try:
            dev = self.connect()
            if command == 'stage':
                dev.request(STAGE)
                query = dev.query()
                if not self.match(job, query):
                    raise ValueError('Persistent candidate does not match task')
                job['state'] = 'staged'
            elif command == 'abort':
                dev.request(ABORT)
                job['state'] = 'aborted'
                self.close()
            else:
                query = dev.query()
                self.compatible(query)
                if not query['capabilities'] & 4:
                    raise ValueError('Explicit reboot disabled by firmware')
                if not self.match(job, query):
                    raise ValueError('No matching STAGED candidate; refusing reset')
                info = job['package']
                image = struct.pack('<5I', info['image_bytes'], int(info['image_crc32'], 16),
                                    info['release_version'], info['interface_version'], int(info['load_address'], 16))
                dev.request(REBOOT, image, sequence=0)
                job['state'] = 'reboot_acknowledged_not_installation_verified'
                self.close()
            self.save(job)
            return job
        except Exception as error:
            self.close()
            job['error'] = str(error)
            job['prior_state'] = prior_state
            self.save(job)
            raise ValueError(f"Outcome requires query; task={job['task']}: {error}") from error


def control_call(port, token, request, timeout=CONTROL_TIMEOUT_S):
    data = json.dumps(dict(request, token=token)).encode()
    if len(data) > MAX_CONTROL:
        raise ValueError('Control request too large')
    with socket.create_connection(('127.0.0.1', port), timeout) as connection:
        connection.sendall(struct.pack('<I', len(data)) + data)
        size = struct.unpack('<I', exact(connection, 4))[0]
        if size > MAX_CONTROL:
            raise ValueError('Control response too large')
        result = json.loads(exact(connection, size))
    if not result.get('ok'):
        raise ValueError(result.get('error', 'Control request failed'))
    return result['result']


class ControlHandler(socketserver.BaseRequestHandler):
    def handle(self):
        self.request.settimeout(10)
        try:
            size = struct.unpack('<I', exact(self.request, 4))[0]
            if size > MAX_CONTROL:
                raise ValueError('Control request too large')
            request = json.loads(exact(self.request, size))
            if not isinstance(request, dict) or not hmac.compare_digest(str(request.pop('token', '')), self.server.token):
                raise ValueError('Local control authentication failed')
            result = dict(ok=True, result=self.server.service.execute(request))
        except Exception as error:
            result = dict(ok=False, error=str(error))
        data = json.dumps(result).encode()
        self.request.sendall(struct.pack('<I', len(data)) + data)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='mode', required=True)
    serve = sub.add_parser('serve')
    serve.add_argument('--device', required=True)
    serve.add_argument('--device-port', type=int, default=8890)
    serve.add_argument('--control-port', type=int, default=8891)
    serve.add_argument('--spool', type=Path, default=Path('/var/lib/amr_ota'))
    policy = serve.add_mutually_exclusive_group()
    policy.add_argument('--unsigned-lab', action='store_true')
    policy.add_argument('--query-only', action='store_true', help='Only query/local status; reject all changes before device IO')
    call = sub.add_parser('call')
    call.add_argument('--control-port', type=int, default=8891)
    call.add_argument('--token-file', type=Path, default=Path('/var/lib/amr_ota/control.token'))
    call.add_argument('command', choices=['query', 'status', 'enter', 'exit', 'maintenance-status', 'transfer', 'stage', 'abort', 'reboot'])
    call.add_argument('--task')
    call.add_argument('--sha256')
    call.add_argument('--unsigned-lab', action='store_true')
    call.add_argument('--stdin', action='store_true')
    args = parser.parse_args()
    if args.mode == 'serve':
        import fcntl  # RK Linux service; PC uses only the call/SSH CLI.
        os.umask(0o077)
        service = UpgradeService(args.spool, args.device, args.device_port, args.unsigned_lab,
                                 query_only=args.query_only)
        lock_fd = os.open(args.spool / 'service.lock', os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
        try:
            fcntl.flock(lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            os.close(lock_fd)
            parser.error('Spool is owned by another service instance')
        token_file = args.spool / 'control.token'
        if token_file.is_symlink():
            parser.error('Token file must not be a symlink')
        try:
            with socketserver.TCPServer(('127.0.0.1', args.control_port), ControlHandler) as server:
                token = secrets.token_hex(32)
                token_file.write_text(token, encoding='ascii')
                os.chmod(token_file, 0o600)
                server.token, server.service = token, service
                print(json.dumps(dict(event='ota_service_started', control='127.0.0.1',
                                      port=args.control_port, unsigned_lab=args.unsigned_lab,
                                      query_only=args.query_only)), flush=True)
                server.serve_forever()
        finally:
            service.close()
            os.close(lock_fd)
    else:
        import sys
        request = dict(command=args.command, task=args.task, sha256=args.sha256)
        if args.command == 'transfer':
            if not args.stdin or not args.unsigned_lab:
                parser.error('transfer requires --stdin --unsigned-lab')
            data = sys.stdin.buffer.read(MAX_PACKAGE+1)
            if len(data) > MAX_PACKAGE:
                parser.error('Package too large')
            request.update(package_b64=base64.b64encode(data).decode(), unsigned_lab=True,
                           sha256=hashlib.sha256(data).hexdigest())
        try:
            print(json.dumps(control_call(args.control_port, args.token_file.read_text(encoding='ascii').strip(), request), ensure_ascii=False, indent=2))
        except (OSError, ValueError) as error:
            parser.exit(1, f'OTA operation stopped: {error}\n')


if __name__ == '__main__':
    main()
