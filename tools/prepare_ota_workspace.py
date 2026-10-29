"""Restore/verify the pinned SDK into THIS worktree. No network or board access."""
import argparse,hashlib,json,shutil
from pathlib import Path


def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()


def main():
    root=Path(__file__).resolve().parents[1]
    info=json.loads((root/'docs/ota/基线配置.json').read_text(encoding='utf-8'))
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--baseline-dir',type=Path)
    p.add_argument('--verify-only',action='store_true')
    a=p.parse_args()
    baseline=a.baseline_dir or root.parent/info['package_relative_to_workspace']
    lock_path=root/'build/ota-sdk-lock.json'
    source=None
    if baseline.is_dir():
        source=baseline/'依赖/libmicroros'
        hashes=json.loads((baseline/'SDK文件摘要.json').read_text(encoding='utf-8'))
    elif a.verify_only and a.baseline_dir is None and lock_path.is_file():
        lock=json.loads(lock_path.read_text(encoding='utf-8'))
        if lock.get('version')!=1 or lock.get('library_sha256')!=info['library_sha256']:
            raise RuntimeError('Restored SDK lock has a different identity')
        hashes=lock['files']
    else:
        raise RuntimeError('Frozen baseline unavailable; restore once with --baseline-dir <migration-bundle>')
    if not isinstance(hashes,dict) or hashes.get('libmicroros.a')!=info['library_sha256']:
        raise RuntimeError('SDK inventory does not identify the pinned library')
    inventory_bytes=json.dumps(hashes,ensure_ascii=False,sort_keys=True,separators=(',',':')).encode('utf-8')
    if hashlib.sha256(inventory_bytes).hexdigest()!=info['sdk_inventory_sha256']:
        raise RuntimeError('SDK inventory differs from versioned full-file fingerprint')
    target=root/info.get('sdk_relative_to_worktree','build/upper_soc_nc_20261026/libmicroros')
    for name,wanted in hashes.items():
        dst=target/name
        if not dst.resolve().is_relative_to(target.resolve()):
            raise RuntimeError('Dependency path escapes pinned directories')
        if source is not None:
            src=source/name
            if not src.resolve().is_relative_to(source.resolve()):
                raise RuntimeError('Dependency path escapes frozen baseline')
            if sha(src)!=wanted:raise RuntimeError('Frozen dependency changed: '+name)
        if dst.exists() and sha(dst)!=wanted:raise RuntimeError('Worktree dependency differs; not overwriting: '+name)
        if a.verify_only and not dst.exists():raise RuntimeError('Missing dependency: '+name)
    if not a.verify_only:
        for name,wanted in hashes.items():
            dst=target/name
            if not dst.exists():dst.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(source/name,dst)
    manifest=json.loads((target/'interfaces_manifest.json').read_text(encoding='utf-8'))
    if manifest['interface_version']!=info['interface_version'] or manifest['package_version']!=info['message_package_version']:
        raise RuntimeError('SDK interface/package version differs')
    if sha(target/'libmicroros.a')!=info['library_sha256']:raise RuntimeError('Pinned library identity differs')
    for name,wanted in manifest['message_files'].items():
        if sha(root/'ros_msgs/amr_msgs'/name)!=wanted:raise RuntimeError('Message differs from pinned SDK: '+name)
    if sha(root/'microros/colcon-velocity-topics.meta')!=manifest['meta_sha256']:
        raise RuntimeError('micro-ROS meta differs from pinned SDK')
    if not a.verify_only:
        lock_path.parent.mkdir(parents=True,exist_ok=True)
        lock_path.write_text(json.dumps(dict(version=1,library_sha256=info['library_sha256'],files=hashes),
                                       ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    print(f'Pinned SDK verified: {len(hashes)} files, interface_version={manifest["interface_version"]}')


if __name__=='__main__':main()
