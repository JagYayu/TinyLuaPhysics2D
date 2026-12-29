"""Stage and verify a Windows Playground package without launching the executable."""
import argparse
import hashlib
import os
from pathlib import Path
import re
import shutil
import zipfile

from manifest import ENGINES, ROOT, HERE, copy_manifest, entries, make_love, write_archive
from pe_icon import embed_icon, verify_icon
from staging import staging_directory

APP = ROOT / 'love-playground'
LOVE = Path(os.environ.get('LOVE_DIR') or ROOT / '.tools' / 'love')
DIST = ROOT / 'dist'


def read_version():
    src = (DIST / 'TinyLuaPhysics2D.lua').read_text(encoding='utf-8')[:4000]
    m = re.search(r'TLP2D\.version\s*=\s*"([^"]+)"', src)
    if not m:
        raise SystemExit('could not read engine version')
    return m.group(1)

OUT_NAME = 'TinyLuaPhysics2D-Playground-win64'
EXE = 'TinyLuaPhysics2D-Playground.exe'
DLLS = ['love.dll', 'lua51.dll', 'mpg123.dll', 'msvcp120.dll', 'msvcr120.dll', 'OpenAL32.dll', 'SDL2.dll']


def make_standalone(work, game, output):
    output.mkdir()
    love_exe = os.path.join(LOVE, 'love.exe')
    fused = str(output / EXE)
    shutil.copy2(love_exe, fused)
    ico_path = os.path.join(work, 'TinyLuaPhysics2D-Playground.ico')
    icon_sizes = embed_icon(fused, os.path.join(APP, 'assets', 'icon.png'), ico_path)
    groups, icons = verify_icon(fused)
    if not groups or not icons:
        raise SystemExit('icon embedding verification failed')
    print('icon:', icon_sizes, 'sizes,', len(groups), 'group(s),', len(icons), 'image resource(s)')
    with open(fused, 'ab') as out:
        out.write(game.read_bytes())
    for dll in DLLS:
        src = os.path.join(LOVE, dll)
        if not os.path.exists(src):
            raise SystemExit('missing LOVE runtime: ' + dll)
        shutil.copy2(src, output / dll)
    for name in ('license.txt', 'readme.txt'):
        src = os.path.join(LOVE, name)
        shutil.copyfile(src, output / ('LOVE-' + name))
    copy_manifest('release_files.txt', ROOT, output)
    shutil.copyfile(APP / 'fonts/OFL.txt', output / 'OFL-NotoSansSC.txt')
    quickstart = '\n'.join([
        'TinyLuaPhysics2D Physics Playground v' + read_version() + ' (Windows 64-bit, standalone)',
        '=====================================================================',
        '',
        'Double-click TinyLuaPhysics2D-Playground.exe to start. LOVE 11.5 is bundled;',
        'no separate LOVE installation is required.',
        '',
        'The same folder also contains the standard/minified TinyLuaPhysics2D engine inside',
        'the executable archive. The engine source files remain in the repository dist/ folder:',
        '  dist/TinyLuaPhysics2D.lua',
        '  dist/TinyLuaPhysics2DMinified.lua',
        '',
        'Save directory',
        '--------------',
        'By default saves, themes, scripts and playground_settings.json live in:',
        '  %APPDATA%\\TinyLuaPhysicsPlayground',
        'Use the Save tab to redirect, reset or open the save folder. You can also launch with:',
        '  TinyLuaPhysics2D-Playground.exe --save-dir=C:\\path\\to\\folder',
        '',
        'Bundled fonts, locales, themes, the layer configuration and sample scripts are read-only',
        'defaults inside the executable archive. Your own scripts, themes, saved worlds and',
        'playground_settings.json are stored in the active save directory. Folder buttons create',
        'missing directories before opening them in Explorer.',
        '',
        'Tools and shortcuts',
        '-------------------',
        'Select (default) / Move / Rotate / Scale / Drag / Torque tools are in the top bar (V / M / E / X / P / H).',
        'Build button cycles the standard and minified pure-Lua engines.',
        'Hold the force buttons in the Inspector, or hold arrow keys / [ ] while a dynamic body',
        'is selected. Space pauses, S steps one frame, R resets the preset, F fits the view,',
        'G toggles the grid, Esc deselects, Delete deletes the selection.',
        '',
        'Scripts',
        '-------',
        'Open the Script editor from the World tab. Scripts live under scripts/ in the active',
        'save directory and use restricted APIs. Only run trusted scripts. Callbacks include update, render,',
        'colliderBegin/collider/colliderEnd, triggerBegin/trigger/triggerEnd. Scripts cannot access',
        'TLP2D, os, io, debug, require, load, getmetatable or setmetatable.',
        'For larger edits, use VS Code or another external editor and reload the script.',
        '',
        'Layers',
        '------',
        'Open World -> Layers & collision matrix to add custom layers and choose which layers',
        'collide with each other. Objects can pick their layer in the Inspector.',
        '',
        'Source: https://github.com/JagYayu/TinyLuaPhysics2D',
        'License: WTFPL (see LICENSE). LOVE 11.5 is distributed under the zlib license (LOVE-license.txt).',
        'The bundled Noto Sans SC fonts are licensed under the SIL Open Font License (OFL-NotoSansSC.txt).',
        '',
    ])
    with open(output / 'README.txt', 'w', encoding='utf-8', newline='\r\n') as f:
        f.write(quickstart)
    return Path(fused)


def verify(archive, fused):
    expected = {name for name, _ in entries(HERE / 'release_files.txt', ROOT)}
    expected.update(DLLS)
    expected.update([EXE, 'LOVE-license.txt', 'LOVE-readme.txt', 'OFL-NotoSansSC.txt', 'README.txt'])
    with zipfile.ZipFile(archive) as zf:
        if sorted(zf.namelist()) != sorted(OUT_NAME + '/' + name for name in expected) or zf.testzip():
            raise ValueError('Standalone ZIP contents differ from the release list')
        if zf.read(OUT_NAME + '/' + EXE) != fused.read_bytes():
            raise ValueError('Packaged executable differs from staged file')
    with zipfile.ZipFile(fused) as zf:
        game = dict(entries(HERE / 'playground_files.txt', APP))
        game.update({member: DIST / filename for member, filename in ENGINES.items()})
        if sorted(zf.namelist()) != sorted(game):
            raise ValueError('Unexpected embedded files')
        for name, source in game.items():
            if zf.read(name) != source.read_bytes():
                raise ValueError('Embedded file mismatch: ' + name)
    print('Verified', len(expected), 'standalone and', len(game), 'embedded files')
    print('ZIP SHA-256', hashlib.sha256(archive.read_bytes()).hexdigest())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='discard verified temporary package and leave dist intact')
    args = parser.parse_args()
    parent = ROOT / '.tools' if args.check else DIST
    parent.mkdir(exist_ok=True)
    with staging_directory(parent, 'tlp-package-') as work:
        stage = work / OUT_NAME
        archive = work / (OUT_NAME + '.zip')
        fused = make_standalone(work, make_love(work), stage)
        write_archive(stage, archive, OUT_NAME + '/')
        verify(archive, fused)
        if args.check:
            return
        target = DIST / OUT_NAME
        previous = work / 'previous'
        if target.exists():
            if not target.is_dir() or target.is_symlink() or target.resolve() != target:
                raise ValueError('Unexpected standalone destination')
            target.rename(previous)
        try:
            stage.rename(target)
            archive.replace(DIST / archive.name)
        except BaseException:
            if not stage.exists():
                target.rename(stage)
            if previous.exists():
                previous.rename(target)
            raise
        print('Standalone', target)
        print('ZIP', DIST / archive.name)


if __name__ == '__main__':
    main()
