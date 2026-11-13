"""Read-only AX-RE1/Baiwei BMS probe; only documented query functions allowed."""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import argparse
from contextlib import nullcontext
import datetime as dt
import json
from pathlib import Path
import socket
import struct
import time

READ_FUNCTIONS = {0x11, 0x12, 0x14, 0x15, 0x16, 0x17, 0x18, 0x1C, 0x20, 0x21, 0x22, 0x23}


def request(fun, payload=b""):
    if fun not in READ_FUNCTIONS:
        raise ValueError("Only read functions are allowed")
    if (fun == 0x23 and payload not in (b"\x00", b"\x01", b"\x02")) or (fun != 0x23 and payload):
        raise ValueError("Invalid query parameter")
    frame = bytes([0x7F, 0x10, 0x02, 6 + len(payload), fun]) + payload
    return frame + bytes([(-sum(frame)) & 255])


def decode(fun, payload):
    pos = 0

    def take(fmt):
        nonlocal pos
        size = struct.calcsize('<' + fmt)
        values = struct.unpack_from('<' + fmt, payload, pos)
        pos += size
        return values[0] if len(values) == 1 else list(values)

    def capacities():
        cycles, remaining, total = take('HHH')
        return dict(cycles=cycles, remaining_Ah=remaining / 10, capacity_Ah=total / 10,
                    soc_percent=remaining * 100 / total if total else None)

    def cells():
        n = take('B')
        if not 1 <= n <= 32:
            raise ValueError('Invalid cell count')
        values = [take('H') for _ in range(n)]
        count = (n + 7) // 8
        balance = int.from_bytes(payload[pos:pos + count], 'little')
        for _ in range(count):
            take('B')
        return dict(cell_count=n, cell_mV=values, balance_bits=balance)

    def temperatures():
        n = take('B')
        if n > 32:
            raise ValueError('Invalid temperature count')
        return [take('b') for _ in range(n)]

    if fun == 0x11:
        result = dict(status_bits=take('I'), bms_current_A=take('h') / 10,
                      max_cell_mV=take('H'), min_cell_mV=take('H'), pack_V=take('H') / 100,
                      max_temp_C=take('b'), min_temp_C=take('b'))
        result.update(capacities())
        result['switch_bits'] = take('B')
    elif fun == 0x12:
        result = dict(status_bits=take('I'), bms_current_A=take('h') / 10)
        result.update(cells())
        result['cell_temp_C'] = temperatures()
        result['mosfet_temp_C'] = temperatures()
        result.update(capacities())
        result['switch_bits'] = take('B')
        result['cell_sum_V'] = sum(result['cell_mV']) / 1000
    elif fun == 0x14:
        result = dict(status_bits=take('I'))
    elif fun == 0x15:
        result = dict(bms_current_A=take('h') / 10)
    elif fun == 0x16:
        result = cells()
    elif fun == 0x17:
        result = dict(cell_temp_C=temperatures())
    elif fun == 0x18:
        result = capacities()
    elif fun == 0x1C:
        result = dict(switch_bits=take('B'))
    elif fun == 0x20:
        result = dict(product_info=payload.rstrip(b'\x00').decode('ascii'))
        pos = len(payload)
    elif fun == 0x21:
        result = dict(serial_number=take('I'))
    elif fun == 0x22:
        fields = [take('B') for _ in range(6)]
        if any((v & 15) > 9 or (v >> 4) > 9 for v in fields):
            raise ValueError('Invalid BCD time')
        result = dict(time_bcd=fields, zero_time=not any(fields))
    elif fun == 0x23:
        status = take('B')
        result = dict(history_status=status, remaining_payload_hex=payload[pos:].hex(' '))
        pos = len(payload)
        if status not in (0, 1, 2, 255):
            raise ValueError('Invalid history status')
    if pos != len(payload):
        raise ValueError(f'Unexpected payload length: used {pos}, received {len(payload)}')
    return result


def query(sock, fun, payload, timeout):
    tx = request(fun, payload)
    record = dict(timestamp=dt.datetime.now().astimezone().isoformat(), function=f'0x{fun:02X}',
                  tx_hex=tx.hex(' ').upper(), rx_hex='', status='timeout')
    buf = bytearray()
    sock.settimeout(timeout)
    start = time.perf_counter()
    sock.sendall(tx)
    first = None
    while time.perf_counter() - start < timeout:
        sock.settimeout(max(0.001, timeout - (time.perf_counter() - start)))
        try:
            chunk = sock.recv(4096)
        except socket.timeout:
            break
        if not chunk:
            record['status'] = 'disconnected'
            break
        if first is None:
            first = (time.perf_counter() - start) * 1000
        buf.extend(chunk)
        if buf and buf[0] != 0x7F:
            record['status'] = 'unexpected_bytes'
            break
        if len(buf) >= 4:
            length = buf[3]
            if length < 6:
                record['status'] = 'invalid_length'
                break
            if len(buf) >= length:
                frame = bytes(buf[:length])
                record['complete_ms'] = round((time.perf_counter() - start) * 1000, 3)
                if len(buf) != length or frame[1:3] != b'\x10\x02' or sum(frame) % 256:
                    record['status'] = 'invalid_frame'
                elif frame[4] == 0:
                    record['status'] = 'bms_error_response'
                elif frame[4] != fun:
                    record['status'] = 'wrong_function'
                else:
                    try:
                        record['decoded'] = decode(fun, frame[5:-1])
                        record['status'] = 'ok'
                    except (ValueError, struct.error, UnicodeError) as exc:
                        record['status'] = 'decode_error'
                        record['error'] = str(exc)
                break
    record['rx_hex'] = bytes(buf).hex(' ').upper()
    record['elapsed_ms'] = round((time.perf_counter() - start) * 1000, 3)
    record['first_byte_ms'] = round(first, 3) if first is not None else None
    return record


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--host', default='192.168.58.102')
    ap.add_argument('--port', type=int, default=1001)
    ap.add_argument('--timeout', type=float, default=1.5)
    ap.add_argument('--persistent-only', action='store_true')
    ap.add_argument('--output', required=True)
    args = ap.parse_args()
    path = Path(args.output)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w', encoding='utf-8') as output:
        def run(fun, payload=b'', shared=None):
            # A new TCP session for each transaction prevents late replies from
            # unsupported queries being attributed to the next command.
            with (nullcontext(shared) if shared is not None else socket.create_connection((args.host, args.port), 3)) as sock:
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                record = query(sock, fun, payload, args.timeout)
            output.write(json.dumps(record, ensure_ascii=False) + '\n')
            output.flush()
            print(json.dumps(record, ensure_ascii=False), flush=True)
            time.sleep(0.1)
            return record

        if args.persistent_only:
            with socket.create_connection((args.host, args.port), 3) as sock:
                for _ in range(20):
                    run(0x11, shared=sock)
            return

        for _ in range(3):
            for fun in [0x11, 0x12, 0x14, 0x15, 0x16, 0x17, 0x18, 0x1C, 0x20, 0x21, 0x22]:
                run(fun)
            history = run(0x23, b'\x00')
            if history.get('decoded', {}).get('history_status') in (1, 2):
                run(0x23, b'\x02')
                if history['decoded']['history_status'] == 1:
                    run(0x23, b'\x01')
        for _ in range(20):
            run(0x11)


if __name__ == '__main__':
    main()
