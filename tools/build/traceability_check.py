"""Validate the development baseline's identifiers, files and evidence.

This checks traceability structure, never certifies product behavior.
Paths in 开发追溯基线.json are relative to the firmware repository root.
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
import json
from pathlib import Path


def validate(data, root):
    errors = []
    groups = ('requirements', 'modules', 'interfaces', 'tests', 'packages')
    indexes = {}
    seen = set()
    for group in groups:
        if not isinstance(data.get(group), list) or not data[group]:
            errors.append(f'{group}: missing or empty registry')
        indexes[group] = {}
        for row in data.get(group, []):
            ident = row.get('id', '')
            if not ident or ident in seen:
                errors.append(f'{group}: empty or duplicate id {ident!r}')
            seen.add(ident)
            indexes[group][ident] = row
    for group in groups:
        for row in data.get(group, []):
            ident = row.get('id', '?')
            for target in groups:
                for ref in row.get(target, []):
                    if ref not in indexes[target]:
                        errors.append(f'{ident}: unknown {target} reference {ref}')
            for name in ('files', 'evidence'):
                for value in row.get(name, []):
                    path = Path(value)
                    if path.is_absolute() or '..' in path.parts:
                        errors.append(f'{ident}: non-repository path {value}')
                    elif not (root / path).is_file():
                        errors.append(f'{ident}: missing {name} {value}')
            if group == 'tests':
                if row.get('status') not in ('not_run', 'passed', 'failed', 'historical'):
                    errors.append(f'{ident}: invalid execution status')
                if row.get('status') == 'passed' and not row.get('evidence'):
                    errors.append(f'{ident}: passed without evidence')
            if group == 'requirements':
                for name in ('modules', 'tests', 'packages'):
                    if not row.get(name):
                        errors.append(f'{ident}: missing {name} mapping')
                for target in ('modules', 'tests', 'packages'):
                    for ref in row.get(target, []):
                        other = indexes[target].get(ref)
                        if other is not None and ident not in other.get('requirements', []):
                            errors.append(f'{ident}: asymmetric mapping to {ref}')
    inventory = data.get('files', [])
    listed = set()
    for row in inventory:
        path = row['path']
        if path in listed:
            errors.append(f'duplicate file {path}')
        listed.add(path)
        if not (root / path).is_file():
            errors.append(f'missing inventory file {path}')
        if row.get('module') not in indexes['modules']:
            errors.append(f'{path}: unknown module')
        else:
            module = indexes['modules'][row['module']]
            if path not in module.get('files', []):
                errors.append(f'{path}: missing module file mapping')
        for ref in row.get('requirements', []):
            if ref not in indexes['requirements']:
                errors.append(f'{path}: unknown requirement {ref}')
    for folder in data.get('source_roots', []):
        for path in (root / folder).rglob('*'):
            if path.is_file() and path.suffix.lower() in ('.c', '.h', '.cpp', '.hpp'):
                rel = path.relative_to(root).as_posix()
                if rel not in listed:
                    errors.append(f'unlisted source {rel}')
    # Detect impossible implementation order, including self dependencies.
    visiting, complete = set(), set()

    def visit(ident):
        if ident in visiting:
            errors.append(f'{ident}: cyclic work package dependency')
            return
        if ident in complete or ident not in indexes['packages']:
            return
        visiting.add(ident)
        for dependency in indexes['packages'][ident].get('packages', []):
            visit(dependency)
        visiting.remove(ident)
        complete.add(ident)

    for ident in indexes['packages']:
        visit(ident)
    return errors


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest', type=Path)
    args = parser.parse_args()
    root = _AMR_TOOLS_DIR.parent
    manifest = args.manifest or root / 'docs/development/开发追溯基线.json'
    try:
        data = json.loads(manifest.read_text(encoding='utf-8'))
        errors = validate(data, root)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print(f'traceability: FAIL: {exc}')
        return 1
    for error in errors:
        print(error)
    print(f'traceability: {"FAIL" if errors else "PASS"}; '
          f'{len(data.get("requirements", []))} requirements, '
          f'{len(data.get("files", []))} source files')
    return int(bool(errors))


if __name__ == '__main__':
    raise SystemExit(main())
