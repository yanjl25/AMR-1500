"""Offline AU01 negative matrix against the real C peer; no sockets or hardware.

The peer models NOR and safety inputs. These results do not qualify target
timing, physical safety, power-loss recovery or actual TCP disconnect behavior.
"""
import argparse
import hashlib
import io
import json
from pathlib import Path
import struct
import subprocess
import sys
import zlib

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import ota_package
import ota_tcp as ota

SID = 123


def frame(op, payload=b'', sequence=0, offset=0, session=SID):
    return ota.encode(op, session, sequence, offset, payload)


def packetize(frames):
    out = bytearray()
    for wire in frames:
        if wire is None:  # adapter disconnect then a new connection, no reboot
            out.extend(struct.pack('<II', 0, 0xffffffff))
        else:
            for offset in range(0, len(wire), 7):
                chunk = wire[offset:offset+7]
                out.extend(struct.pack('<I', len(chunk)) + chunk)
    return bytes(out)


class Stream:
    def __init__(self, data):
        self.stream = io.BytesIO(data)

    def recv(self, size):
        return self.stream.read(size)


def cases(package):
    header, body = package[:64], package[64:]
    begin = frame(ota.BEGIN, header)
    first = frame(ota.DATA, body[:192], 1)
    data = [frame(ota.DATA, body[off:off+n], seq, off)
            for seq, (off, n) in enumerate(ota.upload_blocks(len(body)), 1)]
    # Expected response tuple: status, upload_state, received, next_sequence.
    for name, offset, value in (
        ('magic', 0, b'BAD!'), ('board', 8, struct.pack('<I', 0)),
        ('boot_abi', 12, struct.pack('<I', 99)),
        ('interface', 16, struct.pack('<I', 999)),
        ('load_address', 20, struct.pack('<I', 0x08000000)),
        ('image_too_large', 24, struct.pack('<I', ota_package.APP_SIZE+1)),
        ('reserved', 40, b'\x01')):
        bad = bytearray(header)
        bad[offset:offset+len(value)] = value
        struct.pack_into('<I', bad, 60, zlib.crc32(bad[:60]))
        yield 'header_'+name, [frame(ota.BEGIN, bad)], [(6, 0, 0, 0)], 0, 2
    bad = bytearray(header); bad[60] ^= 1
    yield 'header_crc', [frame(ota.BEGIN, bad)], [(6, 0, 0, 0)], 0, 2
    yield 'header_truncated', [frame(ota.BEGIN, header[:-1])], [(1, 0, 0, 0)], 0, 1
    yield 'sequence_skipped', [begin, frame(ota.DATA, body[:192], 2)], [(0, 1, 0, 1), (4, 1, 0, 1)], 1, 1
    yield 'offset_skipped', [begin, frame(ota.DATA, body[:192], 1, 1)], [(0, 1, 0, 1), (4, 1, 0, 1)], 1, 1
    yield 'duplicate_identical', [begin, first, first], [(0, 1, 0, 1), (0, 1, 192, 2), (0, 1, 192, 2)], 2, 1
    changed = bytearray(body[:192]); changed[-1] ^= 1
    yield 'duplicate_conflicting', [begin, first, frame(ota.DATA, changed, 1)], [(0, 1, 0, 1), (0, 1, 192, 2), (4, 1, 192, 2)], 2, 1
    yield 'premature_finish', [begin, first, frame(ota.FINISH, sequence=1)], [(0, 1, 0, 1), (0, 1, 192, 2), (4, 1, 192, 2)], 2, 1
    bad_body = bytearray(body); bad_body[-1] ^= 1
    corrupt_data = [frame(ota.DATA, bad_body[off:off+n], seq, off)
                    for seq, (off, n) in enumerate(ota.upload_blocks(len(body)), 1)]
    good_responses = [(0, 1, 0, 1)] + [(0, 1, off+n, seq+1)
                      for seq, (off, n) in enumerate(ota.upload_blocks(len(body)), 1)]
    yield 'body_crc', [begin]+corrupt_data+[frame(ota.FINISH, sequence=len(data))], good_responses+[(6, 4, len(body), len(data)+1)], 4, 2
    invalid = bytearray(body); struct.pack_into('<I', invalid, 0, 0)
    bad_header = bytearray(header)
    struct.pack_into('<I', bad_header, 28, zlib.crc32(invalid))
    struct.pack_into('<I', bad_header, 60, zlib.crc32(bad_header[:60]))
    invalid_data = [frame(ota.DATA, invalid[off:off+n], seq, off)
                    for seq, (off, n) in enumerate(ota.upload_blocks(len(body)), 1)]
    yield 'invalid_vector', [frame(ota.BEGIN, bad_header)]+invalid_data+[frame(ota.FINISH, sequence=len(data))], good_responses+[(6, 4, len(body), len(data)+1)], 4, 2
    yield 'disconnect_no_resume', [begin, first, None, frame(ota.DATA, body[192:448], 2, 192)], [(0, 1, 0, 1), (0, 1, 192, 2), (3, 0, 192, 2)], 2, 2
    # Successful FINISH must still leave persistent metadata unchanged.
    yield 'finish_without_registration', [begin]+data+[frame(ota.FINISH, sequence=len(data))], good_responses+[(0, 2, len(body), len(data)+1)], 4, 1
    for name, offset, value in (
        ('magic', 0, b'BAD!'), ('version', 4, b'\x02'),
        ('reserved', 7, b'\x01'), ('length', 20, struct.pack('<H', 257)),
        ('header_crc', 28, b'\x00\x00\x00\x00'),
        ('payload_crc', 32, b'X')):
        bad = bytearray(begin)
        bad[offset:offset+len(value)] = value
        if name != 'header_crc':
            struct.pack_into('<I', bad, 28, zlib.crc32(bad[:28]))
        # NULL programs denotes fail-closed parser: the host peer exits at the
        # adapter's disconnect boundary. No post-close storage claim is made.
        yield 'wire_'+name, [bytes(bad)], [], None, None


def run_case(peer, name, wires, expected, programs, maintenance):
    prefix = [frame(ota.QUERY), frame(ota.ENTER_MAINTENANCE)]
    suffix = [frame(ota.QUERY), frame(ota.MAINTENANCE_STATUS)]
    stdin = packetize(prefix+wires+suffix)
    record = dict(case=name, input_sha256=hashlib.sha256(stdin).hexdigest(),
                  requests_hex=[None if w is None else w.hex() for w in prefix+wires+suffix],
                  replies=[], expected=expected,
                  target_status='not_run', transport='fragmented_stdio_not_TCP')
    try:
        proc = subprocess.run([str(peer), '--maintenance'], input=stdin,
                              capture_output=True, timeout=10)
        record['peer_returncode'] = proc.returncode
        if proc.returncode != (3 if programs is None else 0):
            raise AssertionError(f'C peer exited {proc.returncode}: {proc.stderr!r}')
        stream = Stream(proc.stdout)
        while stream.stream.tell() < len(proc.stdout):
            reply = ota.receive(stream)
            record['replies'].append(dict(op=reply['op'], session=reply['session'],
                sequence=reply['sequence'], words=list(struct.unpack('<'+'I'*(len(reply['body'])//4), reply['body']))))
        replies = record['replies']
        assert replies[0]['words'][:4] == [0, 0, 0, 0], 'baseline QUERY'
        assert replies[1]['words'][0] == 0 and replies[1]['words'][4] == 1, 'explicit enter'
        if programs is None:
            assert len(replies) == 2, 'corrupt frame or following QUERY was dispatched'
            record.update(result='passed', limit='peer exits on parser close; post-close NOR not observed')
            return record
        assert len(replies) == len(expected)+4, 'unexpected reply count'
        request_wires = [w for w in prefix+wires+suffix if w is not None]
        for wire, response in zip(request_wires, replies):
            assert response['op'] == wire[5], 'response opcode mismatch'
            assert response['session'] == struct.unpack_from('<I', wire, 8)[0], 'response session mismatch'
            assert response['sequence'] == struct.unpack_from('<I', wire, 12)[0], 'response sequence mismatch'
        assert [r['words'][:4] for r in replies[2:-2]] == [list(x) for x in expected], 'status/progress mismatch'
        assert replies[-2]['words'][0] == 0, 'final QUERY failed'
        assert replies[-2]['words'][4:] == replies[0]['words'][4:], 'persistent metadata changed'
        assert replies[-1]['words'][0] == 0 and replies[-1]['words'][4] == maintenance, 'maintenance state mismatch'
        record['cost'] = json.loads(proc.stderr)
        assert record['cost']['candidate_programs'] == programs, 'unexpected NOR writes'
        record['result'] = 'passed'
    except (AssertionError, ValueError, ConnectionError, struct.error,
            IndexError, subprocess.TimeoutExpired, OSError) as error:
        record.update(result='failed', error=str(error))
    return record


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--peer', type=Path, required=True)
    parser.add_argument('--evidence', type=Path, help='New directory; never overwrite evidence')
    args = parser.parse_args()
    if args.evidence:
        args.evidence.mkdir(parents=True, exist_ok=False)
    body = bytearray(512)
    struct.pack_into('<II', body, 0, ota_package.HANDOFF_BASE, ota_package.APP_BASE+257)
    package = ota_package.build(bytes(body), 7)
    results = []
    for case in cases(package):
        record = run_case(args.peer.resolve(), *case)
        results.append(record)
        if args.evidence:
            (args.evidence/(record['case']+'.json')).write_text(json.dumps(record, indent=2)+'\n', encoding='utf-8')
    summary = dict(scope='host_only_real_C_parser_download_maintenance',
        peer_sha256=hashlib.sha256(args.peer.read_bytes()).hexdigest(),
        cases=len(results), passed=sum(r['result']=='passed' for r in results),
        target_status='not_run', network_access=False, cases_results=results)
    if args.evidence:
        (args.evidence/'summary.json').write_text(json.dumps(summary, indent=2)+'\n', encoding='utf-8')
    print(json.dumps(summary, indent=2))
    return 0 if summary['passed'] == summary['cases'] else 1


if __name__ == '__main__':
    sys.exit(main())
