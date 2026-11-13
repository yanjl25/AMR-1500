"""Record identities of the dirty source tree, middleware and local build.

Read-only with respect to firmware/hardware; writes one evidence JSON. A capture
is an identity record, not a successful build or hardware verification claim.
"""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import argparse
import hashlib
import json
from pathlib import Path
import subprocess
from datetime import datetime, timezone


def digest(path):
    checksum = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            checksum.update(chunk)
    return checksum.hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build-dir', default='build/target_retrace_20261012')
    parser.add_argument('--out', default='docs/development/evidence/identity.json')
    args = parser.parse_args()
    root = _AMR_TOOLS_DIR.parent
    output = (root / args.out).resolve()
    if not output.is_relative_to(root):
        parser.error('output must stay inside the firmware repository')
    manifest = json.loads((root / 'docs/development/开发追溯基线.json').read_text(encoding='utf-8'))
    sources = {row['path'] for row in manifest['files']}
    sources.add('CMakeLists.txt')
    sources.add('docs/development/开发追溯基线.json')
    for folder in ('tools', 'tests'):
        for path in (root / folder).rglob('*.py'):
            sources.add(path.relative_to(root).as_posix())
    for folder in ('cmake', 'ld', 'ros_msgs', 'microros', 'vendor', 'Middlewares'):
        for path in (root / folder).rglob('*'):
            if path.is_file() and '.git' not in path.parts and '__pycache__' not in path.parts:
                sources.add(path.relative_to(root).as_posix())
    cache = root / args.build_dir / 'CMakeCache.txt'
    options = {}
    if cache.exists():
        for line in cache.read_text(encoding='utf-8').splitlines():
            if line.startswith('AMR_') or line.startswith('CMAKE_TOOLCHAIN_FILE:'):
                key, value = line.split('=', 1)
                options[key] = value
    libraries = {}
    lib_dir = options.get('AMR_MICROROS_LIB_DIR:PATH')
    if lib_dir:
        for path in Path(lib_dir).rglob('*.a'):
            libraries[path.name] = digest(path)
    artifacts = {}
    for suffix in ('elf', 'hex', 'bin'):
        path = root / args.build_dir / f'amr_firmware.{suffix}'
        if path.is_file():
            artifacts[path.name] = {'bytes': path.stat().st_size, 'sha256': digest(path)}
    def git(arguments):
        result = subprocess.run(['git', '-C', str(root), *arguments],
                                capture_output=True, text=True, encoding='utf-8', errors='replace')
        return {'returncode': result.returncode, 'output': result.stdout.strip()}
    data = {
        'captured_utc': datetime.now(timezone.utc).isoformat(),
        'scope': 'local source/build identity only; not hardware identity',
        'git_head': git(['rev-parse', 'HEAD']),
        'git_status': git(['status', '--short']),
        'source_sha256': {name: digest(root / name) for name in sorted(sources)},
        'build_options': options, 'microros_library_sha256': libraries,
        'artifacts': artifacts,
    }
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    print(f'Captured {len(sources)} source/config/dependency files and {len(artifacts)} artifacts')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
