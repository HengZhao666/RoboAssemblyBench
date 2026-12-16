"""从普通检出或 GitHub ZIP 构建隔离的 Beam v270 运行目录。只用标准库。"""

import gzip
import hashlib
import json
import shutil
import tarfile
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT / 'artifacts/beam_v270'
LEGACY = ROOT / 'artifacts/beam_physical'
RUNTIME = ROOT / 'outputs/beam_v270/runtime'
MANIFEST = json.loads((DATA / 'manifest.json').read_text(encoding='utf-8'))


def digest(path):
    sha = hashlib.sha256()
    with path.open('rb') as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b''):
            sha.update(block)
    return sha.hexdigest()


def require(path, expected):
    if not path.is_file() or digest(path) != expected:
        raise SystemExit(f'文件缺失或 SHA-256 不一致，请检查下载内容和运行目录\n{path}')


def populate(tree):
    source = tree / 'source'
    # 仅从旧包读取清单中指定的六个沿用模块。无须检出旧提交或解包旧实验。
    with tarfile.open(LEGACY / 'source_overlay_v239.tar.gz', 'r:gz') as archive:
        members = {m.name.removeprefix('./'): m for m in archive.getmembers() if m.isfile()}
        for name in MANIFEST['source']:
            dst = source / name
            dst.parent.mkdir(parents=True, exist_ok=True)
            override = DATA / 'reference/source' / name
            if override.is_file():
                shutil.copyfile(override, dst)
            elif name in members:
                with archive.extractfile(members[name]) as src, dst.open('wb') as target:
                    shutil.copyfileobj(src, target)
            else:
                shutil.copyfile(ROOT / name, dst)
    for name in MANIFEST['assets']:
        dst = source / name
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(ROOT / name, dst)

    (tree / 'tools').mkdir()
    for name in MANIFEST['tools']:
        src = DATA / 'reference/tools' / name
        if not src.is_file():
            src = LEGACY / 'launch_round62/tools' / name
        shutil.copyfile(src, tree / 'tools' / name)

    for name, checksum in MANIFEST['geometry'].items():
        src = LEGACY / 'geometry' / name
        dst = tree / 'geometry' / name
        dst.parent.mkdir(parents=True, exist_ok=True)
        if name.endswith('.json'):
            with gzip.open(str(src) + '.gz', 'rb') as handle, dst.open('wb') as target:
                shutil.copyfileobj(handle, target)
        else:
            require(src, checksum)
            if name.endswith('sweep_model.py'):
                # 去掉旧机的 geometry_deps 路径。python-fcl 从当前环境加载。
                lines = src.read_text(encoding='utf-8').splitlines(keepends=True)
                lines = ['sys.path.insert(0, str(C))\n' if s.startswith('sys.path[:0]=') else s for s in lines]
                dst.write_text(''.join(lines), encoding='utf-8')
            else:
                shutil.copyfile(src, dst)


def verify(tree):
    for group, directory in [('source', 'source'), ('assets', 'source'), ('tools', 'tools'), ('geometry', 'geometry')]:
        for name, checksum in MANIFEST[group].items():
            if name == 'geometry_tools/sweep_model.py':
                checksum = MANIFEST['portable_sweep_sha256']
            require(tree / directory / name, checksum)


def main():
    if RUNTIME.exists():
        verify(RUNTIME)
    else:
        RUNTIME.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=RUNTIME.parent) as tmp:
            tree = Path(tmp) / 'runtime'
            populate(tree)
            verify(tree)
            tree.rename(RUNTIME)
    print(f"Beam v270 校验通过，{len(MANIFEST['source'])} 份源码和配置、{len(MANIFEST['assets'])} 份资产、7 个运行脚本、3 个几何文件。")


if __name__ == '__main__':
    main()
