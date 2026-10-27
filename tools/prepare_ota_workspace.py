"""Restore/verify the pinned SDK into THIS worktree. No network or board access."""
import argparse,hashlib,json,shutil
from pathlib import Path


def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()


def main():
    root=Path(__file__).resolve().parents[1]
    info=json.loads((root/'docs/ota/基线配置.json').read_text(encoding='utf-8'))
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--baseline-dir',type=Path,default=root.parent/info['package_relative_to_workspace'])
    p.add_argument('--verify-only',action='store_true')
    a=p.parse_args();source=a.baseline_dir/'依赖/libmicroros'
    hashes=json.loads((a.baseline_dir/'SDK文件摘要.json').read_text(encoding='utf-8'))
    target=root/'build/upper_soc_nc_20261026/libmicroros'
    for name,wanted in hashes.items():
        src=source/name;dst=target/name
        if not src.resolve().is_relative_to(source.resolve()) or not dst.resolve().is_relative_to(target.resolve()):
            raise RuntimeError('Dependency path escapes pinned directories')
        if sha(src)!=wanted:raise RuntimeError('Frozen dependency changed: '+name)
        if dst.exists() and sha(dst)!=wanted:raise RuntimeError('Worktree dependency differs; not overwriting: '+name)
        if a.verify_only and not dst.exists():raise RuntimeError('Missing dependency: '+name)
    if not a.verify_only:
        for name,wanted in hashes.items():
            dst=target/name
            if not dst.exists():dst.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(source/name,dst)
    manifest=json.loads((target/'interfaces_manifest.json').read_text(encoding='utf-8'))
    if sha(target/'libmicroros.a')!=info['library_sha256']:raise RuntimeError('Pinned library identity differs')
    for name,wanted in manifest['message_files'].items():
        if sha(root/'ros_msgs/amr_msgs'/name)!=wanted:raise RuntimeError('Message differs from pinned SDK: '+name)
    if sha(root/'microros/colcon-velocity-topics.meta')!=manifest['meta_sha256']:
        raise RuntimeError('micro-ROS meta differs from pinned SDK')
    print(f'Pinned SDK verified: {len(hashes)} files, interface_version={manifest["interface_version"]}')


if __name__=='__main__':main()
