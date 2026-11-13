"""Inventory workspace storage; reversibly archive old unreferenced loose build files.

Default commands only write reports. apply/restore require --execute. No device,
network, firmware programming, recursive deletion or sealed-package rewriting.
"""
import argparse
import collections
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import time

TEXT={'.py','.ps1','.sh','.md','.json','.jsonl','.log','.txt','.yaml','.yml','.cmake','.xml','.ini','.toml','.c','.h'}
PRUNE={'.git','__pycache__','node_modules','vendor','Middlewares','libmicroros','依赖','归档','_git_backup','_old_git'}
TOKENS=re.compile(rb'(?<![A-Za-z0-9_.-])([A-Za-z0-9_.-]+\.[A-Za-z0-9]{1,8})(?![A-Za-z0-9_.-])')
PINNED={'ota-sdk-lock.json'}
PROTECTED_NAMES=re.compile(r'backup|rescue|known[_-]hosts|identity|option[_-]?bytes',re.I)


def sha(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
    return h.hexdigest()


def save(path,data):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    temp=path.with_name(path.name+'.tmp')
    with temp.open('w',encoding='utf-8',newline='\n') as f:
        json.dump(data,f,ensure_ascii=False,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
    temp.replace(path)


def inside(path,root):
    path=Path(path).resolve();root=Path(root).resolve()
    if path==root or not path.is_relative_to(root):raise ValueError('Path outside permitted directory: '+str(path))
    return path


def context(workspace,worktree='firmware-ota'):
    ws=Path(workspace).resolve();fw=inside(ws/worktree,ws)
    if fw.parent!=ws or not (ws/'docs').is_dir() or not (fw/'CMakeLists.txt').is_file():
        raise ValueError('Expected project docs and a direct firmware worktree')
    return ws,fw,inside(fw/'build',fw)


def linklike(path):
    # WSL LX_SYMLINK reparse points are neither is_symlink nor is_junction
    # on some Windows/Python versions. Never traverse any reparse-point target.
    info=path.lstat()
    return path.is_symlink() or bool(getattr(info,'st_file_attributes',0)&0x400)


def files_under(root):
    def failed(error):raise error
    for current,dirs,files in os.walk(root,followlinks=False,onerror=failed):
        dirs[:]=[d for d in dirs if d not in PRUNE and not linklike(Path(current)/d)]
        for name in files:
            path=Path(current)/name
            if not linklike(path):yield path


def references(path,names):
    found=set();carry=b'';lookup={name.lower():name.decode('ascii') for name in names}
    with path.open('rb') as f:
        head=f.read(2);f.seek(0)
        encoding='utf-16-le' if head==b'\xff\xfe' else 'utf-16-be' if head==b'\xfe\xff' else None
        for block in iter(lambda:f.read(1024*1024),b''):
            if encoding:block=block.decode(encoding,errors='ignore').encode('utf-8')
            raw=carry+block
            found.update(lookup[x.lower()] for x in TOKENS.findall(raw) if x.lower() in lookup)
            carry=raw[-1024:]
    return found


def active_files(names):
    if os.name!='nt':return set(),'non-Windows process inspection unavailable'
    command="[Console]::OutputEncoding = [System.Text.UTF8Encoding]::new($false); Get-CimInstance Win32_Process | Where-Object { $_.Name -match '^(python.*|pwsh|powershell|wsl|bash|openocd)[.]exe$' } | Select-Object ProcessId,CommandLine | ConvertTo-Json -Compress"
    raw=subprocess.check_output(['powershell.exe','-NoProfile','-Command',command],timeout=30)
    rows=json.loads(raw.decode('utf-8-sig')) if raw.strip() else []
    if isinstance(rows,dict):rows=[rows]
    # Never report or persist command lines: they may contain credentials.
    found=set();lookup={name.lower():name.decode('ascii') for name in names}
    for row in rows:
        command=(row.get('CommandLine') or '').encode('utf-8')
        found.update(lookup[x.lower()] for x in TOKENS.findall(command) if x.lower() in lookup)
    return found,'Windows active command-line references inspected; contents not retained'


def tracked_files(root):
    if not (root/'.git').exists():return set()
    raw=subprocess.check_output(['git','-C',str(root),'ls-files','-z'])
    return {root/name for name in raw.decode('utf-8').split('\0') if name}


def plan_archive(workspace,worktree='firmware-ota',min_age_hours=24,active=None):
    if min_age_hours<24:raise ValueError('Minimum archival age is24hours')
    ws,fw,build=context(workspace,worktree);now=time.time_ns()
    loose={p.name:p for p in build.iterdir() if not linklike(p) and p.is_file()}
    candidates={};kept={};tracked=tracked_files(ws)|tracked_files(fw)
    for name,path in loose.items():
        if path in tracked:kept[name]='version-controlled file';continue
        if name in PINNED or PROTECTED_NAMES.search(name) or not name.isascii() or name.startswith('.') or path.suffix.lower() not in TEXT|{'.zip','.gz'}:
            kept[name]='pinned/configuration/binary/unsupported name';continue
        if now-path.stat().st_mtime_ns<min_age_hours*3600*10**9:
            kept[name]='recent file';continue
        candidates[name]=path
    encoded={n.encode('ascii') for n in candidates}
    roots=[ws/'docs',ws/'tools',ws/'build',ws/'firmware',fw,ws/'deliverables',ws/'backups']
    edges={n:set() for n in candidates};anchored=set();referrers={};seen=set();scanned=0
    for root in roots:
        if not root.exists():continue
        for path in files_under(root):
            path=path.resolve()
            if path in seen:continue
            seen.add(path)
            if path==ws/'docs/存储目录清单.json' or path.suffix.lower() not in TEXT:continue
            hits=references(path,encoded);scanned+=1
            if path.parent==build and path.name in candidates:edges[path.name].update(hits)
            else:
                anchored.update(hits)
                for name in hits:referrers.setdefault(name,str(path.relative_to(ws)))
    if active is None:
        active,status=active_files(encoded)
        if os.name!='nt':raise RuntimeError('Archival plan requires an explicit trusted active-file list on this platform')
    else:status='Caller supplied active-file set (unit test or reviewed integration)'
    anchored.update(active)
    pending=list(anchored)
    while pending:
        name=pending.pop()
        for dependency in edges.get(name,()):
            if dependency not in anchored:anchored.add(dependency);pending.append(dependency)
    for name in anchored:kept[name]='referenced/active or dependency: '+referrers.get(name,'active/build-file dependency')
    entries=[]
    for name,path in sorted(candidates.items()):
        if name in anchored:continue
        stat=path.stat()
        entries.append({'source':str(path.relative_to(ws)).replace('\\','/'),'name':name,
                        'bytes':stat.st_size,'mtime_ns':stat.st_mtime_ns,'sha256':sha(path)})
    return {'format':'amr-storage-plan-1','workspace':str(ws),'worktree':worktree,'created_utc_ns':now,
        'min_age_hours':min_age_hours,'process_inspection':status,'reference_text_files_scanned':scanned,
        'reference_scope':'Current readable workspace text; frozen ZIP internals and dynamically constructed paths are not interpreted. Archive preserves original paths/hashes for restoration.',
        'entries':entries,'kept_loose':kept,'loose_count':len(loose),'bytes_to_archive':sum(e['bytes'] for e in entries)}


def bucket(name):
    suffix=Path(name).suffix.lower()
    if suffix=='.py':return '历史脚本'
    if suffix in ('.log','.jsonl'):return '采集与日志'
    if suffix in ('.zip','.gz'):return '历史压缩包'
    if suffix=='.json':return '结果与元数据'
    return '其他记录'


def apply_archive(plan,destination,execute=False,active=None):
    ws,fw,build=context(plan['workspace'],plan['worktree'])
    if plan.get('format')!='amr-storage-plan-1':raise ValueError('Unknown plan')
    archive_root=inside(ws/'归档',ws)
    destination=inside(destination,archive_root)
    if destination.exists():raise FileExistsError(destination)
    if not execute:return {'status':'plan_only','files':len(plan['entries']),'destination':str(destination)}
    # Recheck new references, ages, active uses and every byte before any move.
    fresh=plan_archive(ws,plan['worktree'],plan['min_age_hours'],active)
    allowed={e['source']:e for e in fresh['entries']}
    records=[]
    for entry in plan['entries']:
        if allowed.get(entry['source'])!=entry:raise RuntimeError('File changed, referenced or became active: '+entry['source'])
        source=inside(ws/entry['source'],build)
        if source.parent!=build:raise ValueError('Only loose files may move')
        target=inside(destination/bucket(entry['name'])/entry['name'],destination)
        records.append(dict(entry,destination=str(target.relative_to(ws)).replace('\\','/'),moved=False))
    destination.mkdir(parents=True)
    manifest=destination/'移动清单.json'
    result={'format':'amr-storage-move-1','workspace':str(ws),'worktree':plan['worktree'],
            'status':'STARTED','created_utc_ns':time.time_ns(),'entries':records}
    save(manifest,result)
    try:
        for row in records:
            source=inside(ws/row['source'],build);target=inside(ws/row['destination'],destination)
            if source.stat().st_mtime_ns!=row['mtime_ns'] or sha(source)!=row['sha256']:raise RuntimeError('Source changed: '+row['source'])
            target.parent.mkdir(parents=True,exist_ok=True)
            if target.exists():raise FileExistsError(target)
            source.rename(target)
            if sha(target)!=row['sha256']:raise RuntimeError('Moved file hash mismatch')
            row['moved']=True;save(manifest,result)
        result['status']='PASS_all_moved_and_sha256_verified'
    except BaseException as exc:
        result['status']='FAILED_no_automatic_retry';result['error']=str(exc);raise
    finally:save(manifest,result)
    return {'status':result['status'],'files':len(records),'bytes':sum(e['bytes'] for e in records),'manifest':str(manifest)}


def restore_archive(manifest,execute=False,workspace=None):
    manifest=Path(manifest).resolve();result=json.loads(manifest.read_text(encoding='utf-8'))
    if result.get('format')!='amr-storage-move-1':raise ValueError('Unknown move manifest')
    ws,_,build=context(workspace or result['workspace'],result['worktree']);inside(manifest,inside(ws/'归档',ws))
    pairs=[]
    for row in result['entries']:
        original=inside(ws/row['source'],build);archived=inside(ws/row['destination'],manifest.parent)
        if original.parent!=build:raise ValueError('Only loose build files may restore')
        if original.exists():raise FileExistsError(original)
        if sha(archived)!=row['sha256']:raise ValueError('Archive checksum mismatch')
        pairs.append((archived,original,row['sha256']))
    if execute:
        build.mkdir(parents=True,exist_ok=True)
        for archived,original,digest in pairs:
            if original.exists():raise FileExistsError(original)
            archived.rename(original)
            if sha(original)!=digest:raise ValueError('Restore checksum mismatch')
    return {'status':'restored' if execute else 'restore_plan_only','files':len(pairs),'workspace':str(ws)}


def tree_size(path):
    count=total=errors=0
    def failed(_):
        nonlocal errors
        errors+=1
    for current,dirs,files in os.walk(path,followlinks=False,onerror=failed):
        dirs[:]=[d for d in dirs if not linklike(Path(current)/d)]
        for name in files:
            p=Path(current)/name
            try:
                if linklike(p):continue
                total+=p.stat().st_size;count+=1
            except OSError:errors+=1
    return count,total,errors


def inventory(workspace,worktree='firmware-ota',verify=False):
    ws,fw,build=context(workspace,worktree);rows=[];manifests=[];loose=[]
    config=json.loads((fw/'docs/ota/基线配置.json').read_text(encoding='utf-8'))
    sdk=(fw/config['sdk_relative_to_worktree']).resolve()
    for base in (ws/'build',ws/'firmware/build',build,ws/'deliverables',ws/'backups',ws/'归档'):
        if not base.exists():continue
        direct=[p for p in base.iterdir() if not linklike(p) and p.is_file()]
        loose.append({'path':str(base.relative_to(ws)).replace('\\','/'),'files_count':len(direct),
                      'logical_bytes':sum(p.stat().st_size for p in direct)})
        for p in sorted(base.iterdir()):
            if linklike(p) or not p.is_dir():continue
            count,size,errors=tree_size(p)
            if p==sdk.parent:role='active_sdk_dependency_keep'
            elif base==ws/'backups':role='rescue_or_flash_backup_keep'
            elif base==ws/'deliverables':role='sealed_delivery_or_group_keep'
            elif base==ws/'归档':role='historical_files_with_restore_map_keep'
            elif (p/'CMakeCache.txt').exists():role='configured_build_keep_until_dependency_review'
            else:role='capture_dependency_or_historical_data_keep'
            rows.append({'path':str(p.relative_to(ws)).replace('\\','/'),'role':role,
                         'files_count':count,'logical_bytes':size,'stat_errors':errors})
    for base in (ws/'deliverables',ws/'backups'):
        if not base.exists():continue
        for p in files_under(base):
            if p.name not in ('交付清单.json','manifest.json','package-manifest.json'):continue
            try:
                data=json.loads(p.read_text(encoding='utf-8-sig'))
                if not isinstance(data,dict):raise ValueError('Manifest is not an object')
            except (ValueError,OSError) as exc:
                manifests.append({'path':str(p.relative_to(ws)).replace('\\','/'),'checksum_status':'unreadable_not_verified','error':str(exc)});continue
            items=data.get('files')
            record={'path':str(p.relative_to(ws)).replace('\\','/'),'manifest_sha256':sha(p),
                'kind':data.get('kind'),'source_commit':data.get('source_commit_declared'),
                'application_version':data.get('baseline_version'),'checksum_status':'not_run'}
            if isinstance(items,dict) and items and all(isinstance(v,str) and re.fullmatch('[0-9a-fA-F]{64}',v) for v in items.values()):
                if verify:
                    bad=[];resolved={}
                    for name,digest in items.items():
                        try:
                            target=inside(p.parent/name,p.parent)
                            # Some historical packages keyed firmware by basename
                            # while storing it under firmware/. Record the exact
                            # resolved location; never move or rewrite the bundle.
                            if not target.exists() and re.fullmatch(r'amr_firmware\.(bin|elf|hex|map)',name):
                                legacy=inside(p.parent/'firmware'/name,p.parent)
                                if legacy.is_file():target=legacy;resolved[name]='firmware/'+name
                            if not target.is_file() or sha(target)!=digest.lower():bad.append(name)
                        except ValueError:bad.append(name)
                    record.update(checksum_status='PASS' if not bad else 'FAIL',files_checked=len(items),bad=bad)
                    if resolved:record['legacy_firmware_paths']=resolved
                else:record['declared_files']=len(items)
            else:record['checksum_status']='unrecognized_file_map_not_verified'
            manifests.append(record)
    return {'format':'amr-storage-inventory-1','created_utc_ns':time.time_ns(),'workspace':str(ws),
        'snapshot_not_atomic':True,'size_scope':'Logical file lengths including dependencies; junctions/symlinks excluded, hardlinks not deduplicated; not allocated disk usage or reclaimable space.',
        'directories':rows,'loose_files_by_root':loose,'manifests':manifests,'pinned_sdk':str(sdk.relative_to(ws)).replace('\\','/'),
        'checksum_scope':'File checksums only; not hardware acceptance, release approval or validation of unrecognized schemas.'}


def main():
    p=argparse.ArgumentParser(description=__doc__);sub=p.add_subparsers(dest='command',required=True)
    for name in ('plan','inventory'):
        c=sub.add_parser(name);c.add_argument('--workspace',type=Path,required=True);c.add_argument('--worktree',default='firmware-ota');c.add_argument('--out',type=Path,required=True)
        if name=='plan':c.add_argument('--min-age-hours',type=float,default=24)
        else:c.add_argument('--verify-manifests',action='store_true')
    c=sub.add_parser('apply');c.add_argument('--plan',type=Path,required=True);c.add_argument('--destination',type=Path,required=True);c.add_argument('--execute',action='store_true')
    c=sub.add_parser('restore');c.add_argument('--manifest',type=Path,required=True);c.add_argument('--execute',action='store_true');c.add_argument('--workspace',type=Path,help='Explicit workspace override after copying the same relative archive layout to another machine')
    a=p.parse_args()
    if a.command in ('plan','inventory'):
        ws=Path(a.workspace).resolve();inside(a.out,ws)
        if a.out.suffix.lower()!='.json':raise ValueError('Report output must be JSON')
        if a.command=='plan' and a.out.exists():raise FileExistsError(a.out)
        result=plan_archive(a.workspace,a.worktree,a.min_age_hours) if a.command=='plan' else inventory(a.workspace,a.worktree,a.verify_manifests)
        save(a.out,result)
        print(json.dumps({'report':str(a.out),'entries':len(result.get('entries',result.get('directories',[]))),
                          'bytes_to_archive':result.get('bytes_to_archive'),'manifests':len(result.get('manifests',[]))},ensure_ascii=False))
    elif a.command=='apply':print(json.dumps(apply_archive(json.loads(a.plan.read_text(encoding='utf-8')),a.destination,a.execute),ensure_ascii=False))
    else:print(json.dumps(restore_archive(a.manifest,a.execute,a.workspace),ensure_ascii=False))


if __name__=='__main__':main()
