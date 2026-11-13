"""List grouped tools or export their local Python dependency closure; no device I/O."""
import argparse
import ast
import hashlib
import json
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parent


def catalog():
    return json.loads((ROOT/'工具目录清单.json').read_text(encoding='utf-8'))['entries']


def dependency_closure(names):
    entries={row['entry']:row for row in catalog() if row['entry'].endswith('.py')}
    modules={Path(name).stem:name for name in entries}
    pending=list(names);selected={};external=set()
    while pending:
        name=pending.pop()
        if name in selected:continue
        if name not in entries:raise ValueError('Unknown Python entry: '+name)
        row=entries[name];path=ROOT/row['implementation'];selected[name]=path
        for node in ast.walk(ast.parse(path.read_text(encoding='utf-8-sig'))):
            imports=[]
            if isinstance(node,ast.Import):imports=[a.name.split('.')[0] for a in node.names]
            elif isinstance(node,ast.ImportFrom) and node.level==0 and node.module:imports=[node.module.split('.')[0]]
            for module in imports:
                if module in modules:pending.append(modules[module])
                elif module not in sys.stdlib_module_names and module!='__future__':external.add(module)
    return selected,sorted(external)


def export_tools(names,destination):
    destination=Path(destination).resolve()
    if destination.exists() or destination.is_relative_to(ROOT):
        raise ValueError('Use a new directory outside tools; existing bundles are never overwritten')
    selected,external=dependency_closure(names)
    destination.mkdir(parents=True)
    hashes={}
    for name,path in sorted(selected.items()):
        raw=path.read_bytes();(destination/name).write_bytes(raw)
        hashes[name]=hashlib.sha256(raw).hexdigest()
    profile=ROOT/'fastdds_udp_only.xml'
    if profile.exists():
        raw=profile.read_bytes();(destination/profile.name).write_bytes(raw)
        hashes[profile.name]=hashlib.sha256(raw).hexdigest()
    report={'format':1,'entries':names,'files':hashes,'external_python_modules':external,
        'scope':'Flat tools-directory Python import closure and DDS profile only. Modules outside tools (including project packages such as rk3576), SDK, firmware, ELF and calibration are not included; protocol compatibility or hardware authorization is not implied.'}
    (destination/'工具导出清单.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    for name,digest in hashes.items():
        if hashlib.sha256((destination/name).read_bytes()).hexdigest()!=digest:raise ValueError('Export verification failed: '+name)
    return report


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    sub=parser.add_subparsers(dest='command',required=True)
    listing=sub.add_parser('list');listing.add_argument('--category')
    exporting=sub.add_parser('export');exporting.add_argument('--entry',action='append',required=True)
    exporting.add_argument('--out',type=Path,required=True)
    args=parser.parse_args()
    if args.command=='list':
        for row in catalog():
            if not args.category or row['category']==args.category:print(json.dumps(row,ensure_ascii=False))
    else:print(json.dumps(export_tools(args.entry,args.out),ensure_ascii=False,indent=2))


if __name__=='__main__':main()
