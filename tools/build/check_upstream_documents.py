"""Check single-source project references; export a pinned, immutable design snapshot."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import zipfile


def normalized(path):
    return Path(path).read_text(encoding='utf-8-sig').replace('\r\n', '\n').encode('utf-8')


def inside(path, root):
    path = Path(path).resolve()
    if not path.is_relative_to(root.resolve()):
        raise ValueError('Path outside workspace: ' + str(path))
    return path


def check(firmware, workspace, refresh=False):
    manifest = firmware / 'docs/上游文档引用.json'
    data = json.loads(manifest.read_text(encoding='utf-8'))
    edges = 0
    for row in data['sources']:
        source = inside(workspace / row['project_path'], workspace)
        digest = hashlib.sha256(normalized(source)).hexdigest()
        for name in row['consumers']:
            consumer = inside(firmware / name, firmware)
            matches = re.findall(r'\]\(([^)]+)\)', consumer.read_text(encoding='utf-8-sig'))
            linked = False
            for href in matches:
                if '://' in href or href.startswith('#'):
                    continue
                path, _, anchor = href.strip('<>').partition('#')
                if (consumer.parent / path).resolve() != source:
                    continue
                if anchor and ('id="' + anchor + '"') not in source.read_text(encoding='utf-8-sig'):
                    raise ValueError('Managed source anchor missing: ' + anchor)
                linked = True
            if not linked:
                raise ValueError('Consumer must link canonical source: ' + name)
            edges += 1
        if refresh:
            row['sha256_utf8_lf'] = digest
        elif digest != row['sha256_utf8_lf']:
            raise ValueError('Upstream document changed: ' + row['project_path']
                             + '; review downstream impact, then --refresh-lock (no runtime synchronization).')
    if refresh:
        manifest.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    return data, edges


def export(data, firmware, workspace, output):
    output = inside(output, workspace)
    if output.suffix != '.zip' or output.exists():
        raise ValueError('Export requires a NEW .zip path within workspace')
    files = {r['project_path'] for r in data['sources']}
    prefix = firmware.name
    for row in data['sources']:
        files.update(prefix + '/' + p for p in row['consumers'])
    files.update(prefix + '/' + p for p in data['export_firmware_files'])
    payload = {}
    for name in sorted(files):
        path = inside(workspace / name, workspace)
        payload[name] = path.read_bytes()
    payload['交接包说明.md'] = (
        '# AMR车体管理工具设计快照\n\n'
        '从docs/车体管理工具/00-总体设计与实施交接.md开始。本文是唯一来源的导出快照，'
        '不是第二份可编辑规范，不回写原仓库。旧包不自动更新。\n\n'
        '保留完整相对布局，在固件目录运行python tools/build/check_upstream_documents.py'
        '及python rk3576/parameters/contract/check_contract.py。这是设计检查，不运行固件/服务。'
        '只核验清单登记的根目录引用边，不宣称本包含所有源码、历史证据、SDK或完整OTA救援资料；'
        '正文中原理图、历史源码/证据等其他链接需完整项目资料。新增OTA HTTP接口尚待冻结，'
        '不得由UI打开设备未支持的安装/重启操作。\n').encode('utf-8')
    inventory = {'format': 'amr-manager-design-snapshot-1', 'source_scope': data['sources'],
                 'files': {p: hashlib.sha256(b).hexdigest() for p, b in payload.items()},
                 'runtime_implemented': False}
    output.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(output, 'x', compression=zipfile.ZIP_DEFLATED) as archive:
        for name, body in payload.items():
            archive.writestr(name, body)
        archive.writestr('交接清单.json', json.dumps(inventory, ensure_ascii=False, indent=2) + '\n')
    return {'path': str(output), 'files': len(payload), 'sha256': hashlib.sha256(output.read_bytes()).hexdigest()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--firmware-root', type=Path)
    parser.add_argument('--workspace', type=Path)
    parser.add_argument('--refresh-lock', action='store_true')
    parser.add_argument('--export', type=Path)
    args = parser.parse_args()
    if args.refresh_lock and args.export:
        parser.error('Review/refresh and export must be separate steps')
    firmware = (args.firmware_root or Path(__file__).resolve().parents[2]).resolve()
    workspace = (args.workspace or firmware.parent).resolve()
    try:
        data, edges = check(firmware, workspace, args.refresh_lock)
        result = {'status': 'PASS_reference_lock_refreshed' if args.refresh_lock else 'PASS_managed_references',
                  'sources': len(data['sources']), 'consumer_edges': edges,
                  'scope': 'Managed canonical document links and UTF8/LF source locks only; not full Markdown or runtime validation.'}
        if args.export:
            result['export'] = export(data, firmware, workspace, args.export)
        print(json.dumps(result, ensure_ascii=False))
    except (OSError, ValueError, KeyError) as exc:
        parser.exit(1, 'Upstream reference check failed: ' + str(exc) + '\n')


if __name__ == '__main__':
    main()
