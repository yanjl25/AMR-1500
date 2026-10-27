"""Offline unsigned development-package builder/checker. No device or network IO.

Not a production updater: CRC detects accidental corruption, not authenticity.
All operations require explicit --unsigned-lab. Never accepts legacy-base bins.
"""
import argparse
import json
import struct
import zlib
from pathlib import Path

APP_BASE = 0x08010000
APP_SIZE = 448 * 1024
BOARD_CLASS = 0xF4070001
BOOT_ABI = 2
HANDOFF_BASE = 0x2001FF80
INTERFACE = 401
HEADER_SIZE = 64


def check_vectors(data):
    if not 512 <= len(data) <= APP_SIZE:
        raise ValueError('Image size must be 512..458752 bytes')
    sp, reset = struct.unpack_from('<II', data)
    if sp & 7 or not (0x20000000 < sp <= HANDOFF_BASE or 0x10000000 < sp <= 0x10010000):
        raise ValueError('Invalid initial stack pointer')
    if not reset & 1 or not APP_BASE <= (reset & ~1) <= APP_BASE + len(data) - 2:
        raise ValueError('Reset vector must be Thumb code inside the offset application')


def build(data, version):
    check_vectors(data)
    if not 0 <= version <= 0xFFFFFFFF:
        raise ValueError('Version must fit uint32')
    header = bytearray(HEADER_SIZE)
    struct.pack_into('<4sHH8I', header, 0, b'AMR1', 1, HEADER_SIZE,
                     BOARD_CLASS, BOOT_ABI, INTERFACE, APP_BASE, len(data),
                     zlib.crc32(data), version, 1)
    struct.pack_into('<I', header, 60, zlib.crc32(header[:60]))
    return bytes(header) + data


def inspect(package):
    if len(package) < HEADER_SIZE:
        raise ValueError('Truncated package header')
    magic, fmt, size, board, abi, interface, base, length, crc, version, flags = struct.unpack_from(
        '<4sHH8I', package)
    if (magic, fmt, size, board, abi, interface, base, flags) != (
            b'AMR1', 1, HEADER_SIZE, BOARD_CLASS, BOOT_ABI, INTERFACE, APP_BASE, 1):
        raise ValueError('Unsupported format/board/ABI/interface/address/flags')
    if any(package[40:60]) or zlib.crc32(package[:60]) != struct.unpack_from('<I', package, 60)[0]:
        raise ValueError('Invalid header CRC or reserved bytes')
    if len(package) != HEADER_SIZE + length:
        raise ValueError('Truncated image or trailing data')
    image = package[HEADER_SIZE:]
    check_vectors(image)
    if zlib.crc32(image) != crc:
        raise ValueError('Image CRC mismatch')
    return dict(format=fmt, board_class=hex(board), boot_abi=abi,
                interface_version=interface, load_address=hex(base),
                image_bytes=length, image_crc32=f'{crc:08x}',
                release_version=version, authentication='UNSIGNED_LAB_ONLY')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    make = sub.add_parser('build')
    make.add_argument('image', type=Path)
    make.add_argument('output', type=Path)
    make.add_argument('--version', type=lambda value: int(value, 0), required=True)
    make.add_argument('--unsigned-lab', action='store_true', required=True)
    read = sub.add_parser('inspect')
    read.add_argument('package', type=Path)
    read.add_argument('--unsigned-lab', action='store_true', required=True)
    args = parser.parse_args()
    try:
        if args.command == 'build':
            data = build(args.image.read_bytes(), args.version)
            summary = inspect(data)
            # Exclusive create avoids silently replacing a release artifact.
            with args.output.open('xb') as output:
                output.write(data)
        else:
            summary = inspect(args.package.read_bytes())
    except (OSError, ValueError, struct.error) as error:
        parser.exit(1, f'OTA package rejected: {error}\n')
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
