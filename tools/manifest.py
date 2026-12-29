"""Explicit source lists shared by the Playground test runner and packager."""
from pathlib import Path
import re
import shutil
import zipfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent


def entries(manifest, root):
    root = Path(root)
    if root.is_symlink() or getattr(root, 'is_junction', lambda: False)():
        raise ValueError(f'Linked manifest root: {root}')
    seen = set()
    for name in Path(manifest).read_text(encoding='utf-8').splitlines():
        # Validate the text before probing any path. No dot directories, drive
        # prefixes, backslashes, alternate streams or parent components.
        parts = name.split('/')
        if not all(re.fullmatch(r'[A-Za-z0-9_][A-Za-z0-9_.-]*', part)
                   and not part.endswith('.') for part in parts):
            raise ValueError(f'Invalid manifest entry: {name!r}')
        if name.casefold() in seen:
            raise ValueError(f'Duplicate manifest entry: {name}')
        seen.add(name.casefold())
        path = root
        for part in parts:
            path = path / part
            if path.is_symlink() or getattr(path, 'is_junction', lambda: False)():
                raise ValueError(f'Linked manifest entry: {name}')
        if not path.is_file() or path.resolve() != root.resolve().joinpath(*parts):
            raise ValueError(f'Missing or redirected manifest entry: {name}')
        yield name, path
    if not seen:
        raise ValueError(f'Empty manifest: {manifest}')


def copy_manifest(manifest, root, destination):
    for name, source in entries(HERE / manifest, root):
        target = Path(destination) / name
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source, target)


ENGINES = {'engine/standard.lua': 'TinyLuaPhysics2D.lua',
           'engine/minified.lua': 'TinyLuaPhysics2DMinified.lua'}


def write_archive(source, target, prefix=''):
    # Only enumerate the fresh staging directory. Omit local mtime and mode.
    with zipfile.ZipFile(target, 'x') as zf:
        for path in sorted(source.rglob('*')):
            if path.is_file():
                info = zipfile.ZipInfo(prefix + path.relative_to(source).as_posix())
                zf.writestr(info, path.read_bytes(), compress_type=zipfile.ZIP_DEFLATED, compresslevel=9)


def make_love(work):
    game = work / 'game'
    copy_manifest('playground_files.txt', ROOT / 'love-playground', game)
    (game / 'engine').mkdir()
    for member, filename in ENGINES.items():
        shutil.copyfile(ROOT / 'dist' / filename, game / member)
    archive = work / 'game.love'
    write_archive(game, archive)
    return archive
