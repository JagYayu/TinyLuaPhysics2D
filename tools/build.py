#!/usr/bin/env python3
"""Build the public single-file distributions from the reviewed source parts.

Requires StyLua (STYLUA, PATH, or .tools/stylua) and Node with luamin
(repo node_modules, LUA_MINIFY_EXT_DIR, or a local VS Code extension).
"""
import argparse
import pathlib
import shutil
import subprocess
import sys
import os

HERE = pathlib.Path(__file__).resolve().parent
REPO_ROOT = HERE.parent
PARTS_DIR = REPO_ROOT / 'src'
from parts import PARTS  # noqa: E402
from staging import staging_directory


def find_stylua():
    candidates = [
        os.environ.get('STYLUA'),
        str(REPO_ROOT / '.tools' / 'stylua' / 'stylua.exe'),
        str(REPO_ROOT / '.tools' / 'stylua' / 'stylua'),
        shutil.which('stylua'),
    ]
    for candidate in candidates:
        if candidate and pathlib.Path(candidate).is_file():
            return candidate
    return None


OUTPUTS = ('TinyLuaPhysics2D.lua', 'TinyLuaPhysics2DMinified.lua')


def build_into(dist_dir):
    out = ''.join((PARTS_DIR / p).read_text(encoding='utf-8') for p in PARTS)

    # Canonical single-file library: UTF-8 without BOM and LF line endings so it
    # loads on every supported Lua version (including Lua 5.1-5.5 and LuaJIT) and
    # remains a drop-in TinyLuaPhysics2D.lua for NecroDancer/WOS mods.
    standard_path = dist_dir / 'TinyLuaPhysics2D.lua'
    standard_path.write_text(out, encoding='utf-8', newline='\n')
    stylua = find_stylua()
    if stylua is None:
        print('StyLua is required to format dist/TinyLuaPhysics2D.lua.', file=sys.stderr)
        print('Install StyLua and put it on PATH, set STYLUA, or place it under .tools/stylua/.', file=sys.stderr)
        return 1
    config_path = str(REPO_ROOT / 'stylua.toml')
    # StyLua occasionally needs a second pass to converge on chained expressions;
    # running it twice guarantees the next `stylua --check` reports no diff.
    for _ in range(2):
        subprocess.run([stylua, '--config-path', config_path, str(standard_path)], check=True)
    out = standard_path.read_text(encoding='utf-8')
    standard_bytes = len(out.encode('utf-8'))
    print('built dist/TinyLuaPhysics2D.lua', len(out.splitlines()), 'lines', standard_bytes, 'bytes (StyLua formatted)')

    # Use the freshly formatted source for both outputs.
    minified_path = dist_dir / 'TinyLuaPhysics2DMinified.lua'
    node = shutil.which('node')
    if node is None:
        print('Node.js is required to run the Lua Minify extension engine (luamin).', file=sys.stderr)
        return 1
    subprocess.run(
        [node, str(HERE / 'minify_lua.js'), '--stdin', str(minified_path)],
        input=out.encode('utf-8'),
        check=True,
    )
    minified_bytes = minified_path.read_bytes()
    print('built dist/TinyLuaPhysics2DMinified.lua', len(minified_bytes), 'bytes',
          f'({len(minified_bytes) * 100.0 / standard_bytes:.1f}% of standard, Lua Minify / luamin)')

    return 0


def publish(stage, dist_dir):
    """Each replace is atomic. Restore earlier files if a later replace fails."""
    replaced = []
    for name in OUTPUTS:
        target = dist_dir / name
        if target.exists():
            shutil.copyfile(target, stage / (name + '.previous'))
    try:
        for name in OUTPUTS:
            os.replace(stage / name, dist_dir / name)
            replaced.append(name)
    except BaseException:
        for name in reversed(replaced):
            backup = stage / (name + '.previous')
            if backup.exists():
                os.replace(backup, dist_dir / name)
            else:
                (dist_dir / name).unlink()
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='compare staged output with dist without publishing')
    args = parser.parse_args()
    dist_dir = REPO_ROOT / 'dist'
    dist_dir.mkdir(exist_ok=True)
    with staging_directory(dist_dir, '.build-') as stage:
        if build_into(stage):
            return 1
        if args.check:
            stale = [name for name in OUTPUTS if not (dist_dir / name).is_file()
                     or (stage / name).read_bytes() != (dist_dir / name).read_bytes()]
            if stale:
                print('Rebuild required:', ', '.join(stale), file=sys.stderr)
                return 1
            print('Both distributions match the source byte-for-byte.')
        else:
            publish(stage, dist_dir)
    return 0


if __name__ == '__main__':
    sys.exit(main())
