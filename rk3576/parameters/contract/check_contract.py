"""Check design assets and golden examples only; never contacts devices/services."""
import argparse
import hashlib
import json
from pathlib import Path
import struct
import subprocess
import sys
import zlib


def require(condition, message):
    if not condition:
        raise ValueError(message)


def encode(rows, values):
    result = bytearray()
    for row in sorted(rows, key=lambda r: r['id']):
        value = values[row['key']]
        typ = {'i64': 1, 'bool': 2, 'i64_array': 3}[row['type']]
        body = bytes([value]) if typ == 2 else (
            b''.join(struct.pack('<q', v) for v in value) if typ == 3 else struct.pack('<q', value))
        result.extend(struct.pack('<HBBHH', row['id'], typ, 0, len(body), 0) + body)
    return bytes(result)


def validate(rows, patch):
    indexed = {r['key']: r for r in rows}
    values = {r['key']: r['default'] for r in rows}
    for key, value in patch.items():
        r = indexed.get(key)
        if not r or r['access'] != 'maintenance_write' or type(value) is not int:
            return 'PV-01'
        if not r['minimum'] <= value <= r['maximum']:
            return 'PV-01'
        values[key] = value
    lift = lambda key: values['lift.action.' + key]
    rotate = lambda key: values['rotate.action.' + key]
    if not (lift('home_fine_speed') <= lift('home_fast_speed') <= lift('max_speed')
            and lift('home_exit_speed') <= lift('max_speed')
            and rotate('scan_speed') <= rotate('max_speed')
            and rotate('exit_speed') <= rotate('max_speed')):
        return 'PV-02'
    if (values['chassis.max_linear_mm_s'] > 4 * values['chassis.deceleration_mm_s2']
            or values['chassis.max_angular_mrad_s'] > 4 * values['chassis.angular_deceleration_mrad_s2']):
        return 'PV-03'
    return None  # Only sample rules01..03; does not replace full C validator.


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--verify-sources', action='store_true', help='Also verify baseline source hashes in a full firmware checkout')
    args = parser.parse_args()
    here = Path(__file__).resolve().parent
    root = here.parents[2]
    upstream = subprocess.run([sys.executable, str(root / 'tools/build/check_upstream_documents.py')],
                              capture_output=True, text=True, encoding='utf-8', timeout=30)
    require(upstream.returncode == 0,
            'Canonical project document missing/changed; use full project or exported snapshot: '
            + upstream.stdout + upstream.stderr)
    registry = json.loads((root / 'config/vehicle_parameters.json').read_text(encoding='utf-8'))
    examples = json.loads((here / 'examples.json').read_text(encoding='utf-8'))
    api = json.loads((here / 'openapi.json').read_text(encoding='utf-8'))
    rows = registry['parameters']
    require(registry['schema_version'] == 2
            and api['components']['schemas']['Schema']['properties']['schema_version']['const'] == 2,
            'Immediate-activation schema version mismatch')
    snapshot_props = api['components']['schemas']['Snapshot']['properties']
    states = api['components']['schemas']['Operation']['properties']['state']['enum']
    require('pending_restart' not in snapshot_props and 'activation_state' in snapshot_props,
            'Obsolete restart-only snapshot contract')
    require({'applying', 'saved_applied', 'apply_failed', 'saved_not_applied'}.issubset(states)
            and 'saved_pending_restart' not in states, 'Incomplete immediate-activation operation states')
    require(len(rows) == 112, 'Unexpected registry count')
    require(len({r['id'] for r in rows}) == len(rows), 'Duplicate parameter ID')
    require(len({r['key'] for r in rows}) == len(rows), 'Duplicate parameter key')
    require(sum(r['access'] == 'maintenance_write' for r in rows) == 17, 'Write scope changed')
    for r in rows:
        require(r['label'] and r['unit'] and r['activation'] == ('immediate_after_persist_and_consumer_ack' if r['access'] == 'maintenance_write' else 'read_only'), 'Incomplete metadata')
        if r['access'] == 'maintenance_write':
            require(type(r['default']) is int and r['minimum'] == 1
                    and r['maximum'] == r['default'] and r['step'] == 1, 'Invalid reduction-only range')
    if args.verify_sources:
        for source in registry['source_checks']:
            require(hashlib.sha256((root / source['path']).read_bytes()).hexdigest()
                    == source['worktree_sha256'], 'Baseline source differs: ' + source['path'])
    schema = {k: registry[k] for k in ('schema_version', 'profile', 'parameters')}
    digest = hashlib.sha256(json.dumps(schema, ensure_ascii=False, sort_keys=True,
                                      separators=(',', ':')).encode()).hexdigest()
    require(digest == examples['schema_hash'], 'Schema hash mismatch')
    values = {r['key']: r['default'] for r in rows}
    payload = encode(rows, values)
    require(len(payload) <= 2048 and len(payload) == examples['default_payload_bytes'], 'Payload size')
    require(payload.hex() == examples['default_payload_hex'], 'Default TLV mismatch')
    require(hashlib.sha256(payload).hexdigest() == examples['default_payload_sha256'], 'Default hash mismatch')
    require(validate(rows, {}) is None, 'Defaults violate sample rules')
    require(validate(rows, examples['valid_patch']) is None, 'Legal sample rejected')
    candidate = dict(values, **examples['valid_patch'])
    identity = examples['valid_identity_example']
    require(hashlib.sha256(encode(rows, candidate)).hexdigest() == identity['candidate_hash'], 'Candidate hash')
    request_id = bytes.fromhex(identity['request_id'])
    operation_id = struct.unpack('<Q', hashlib.sha256(request_id).digest()[:8])[0]
    require(format(operation_id, '016x') == identity['operation_id'], 'Operation identity')
    request_bytes = (request_id + bytes.fromhex(digest) + struct.pack('<I', identity['expected_saved_revision'])
                     + bytes.fromhex(identity['expected_saved_hash']) + bytes.fromhex(identity['candidate_hash']))
    require(hashlib.sha256(request_bytes).hexdigest() == identity['request_hash'], 'Commit identity hash')
    for case in examples['invalid_cases']:
        require(validate(rows, case['patch']) == case['expected_rule'], 'Bad sample expectation')
    for patch in ({'chassis.max_linear_mm_s': True}, {'lift.action.max_speed': 1.5}, {'unknown': 1}):
        require(validate(rows, patch) == 'PV-01', 'Malformed value accepted')
    frame = bytes.fromhex(examples['vp_info_request_hex'])
    require(len(frame) == 32 and frame[:4] == b'VP02' and frame[4] == 2, 'Golden frame header')
    require(zlib.crc32(frame[:28]) == struct.unpack_from('<I', frame, 28)[0], 'Golden header CRC')

    def refs(node):
        if isinstance(node, dict):
            if '$ref' in node:
                target = api
                for part in node['$ref'].removeprefix('#/').split('/'):
                    target = target[part]
            for value in node.values():
                refs(value)
        elif isinstance(node, list):
            for value in node:
                refs(value)
    refs(api)
    ids = []
    for path, methods in api['paths'].items():
        require(not any(word in path for word in ('motion', 'reboot', 'cmd_vel')), 'Forbidden API')
        for method, op in methods.items():
            ids.append(op['operationId'])
            require('409' in op['responses'] and '501' in op['responses'], 'Missing failure contract')
            if method == 'post':
                require('403' in op['responses'] and 'requestBody' in op, 'Unauthenticated write contract')
    require(len(ids) == len(set(ids)), 'Duplicate HTTP operation ID')
    print(json.dumps({'status': 'PASS_design_assets_only', 'parameters': len(rows), 'writable': 17,
                      'default_payload_bytes': len(payload), 'http_operations': len(ids),
                      'baseline_source_files_verified': len(registry['source_checks']) if args.verify_sources else 0,
                      'upstream_documents_verified': True,
                      'schema_hash': digest, 'http_or_firmware_runtime_tested': False}))


if __name__ == '__main__':
    main()
