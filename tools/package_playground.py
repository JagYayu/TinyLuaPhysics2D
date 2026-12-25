import os, sys, shutil, zipfile, re, stat, subprocess
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
from pe_icon import embed_icon, verify_icon
if not os.path.isdir(os.path.join(ROOT, 'love-playground')):
    ROOT = os.getcwd()
APP = os.path.join(ROOT, 'love-playground')
LOVE = os.environ.get('LOVE_DIR') or os.path.join(ROOT, '.tools', 'love')
DIST = os.path.join(ROOT, 'dist')
BUILD = os.environ.get('PACKAGE_BUILD_DIR') or os.path.join(ROOT, '.tools', 'package')

def read_version():
    src = open(os.path.join(DIST, 'TinyLuaPhysics2D.lua'), encoding='utf-8').read(4000)
    m = re.search(r'TLP2D\.version\s*=\s*"([^"]+)"', src)
    if not m:
        raise SystemExit('could not read engine version')
    return m.group(1)

VERSION = read_version()
OUT_NAME = 'TinyLuaPhysics2D-Playground-win64'
OUT_DIR = os.path.join(DIST, OUT_NAME)
ZIP_PATH = os.path.join(DIST, OUT_NAME + '.zip')
LOVE_PATH = os.path.join(BUILD, 'TinyLuaPhysics2D-Playground.love')
STAGE_GAME = os.path.join(BUILD, 'game')
STAGE_OUT = os.path.join(BUILD, OUT_NAME)
EXCLUDED_FILES = {'playground_settings.json', 'crash.log', 'selftest.log', 'smoke.log'}
DLLS = ['love.dll', 'lua51.dll', 'mpg123.dll', 'msvcp120.dll', 'msvcr120.dll', 'OpenAL32.dll', 'SDL2.dll']

def clean(path):
    if os.path.isdir(path):
        shutil.rmtree(path)
    elif os.path.exists(path):
        os.remove(path)

def copy_app():
    clean(STAGE_GAME)
    for dirpath, dirnames, filenames in os.walk(APP):
        rel = os.path.relpath(dirpath, APP)
        dirnames[:] = [d for d in dirnames if d not in ('__pycache__',)]
        target = STAGE_GAME if rel == '.' else os.path.join(STAGE_GAME, rel)
        os.makedirs(target, exist_ok=True)
        for name in filenames:
            if name in EXCLUDED_FILES or name.endswith('.log'):
                continue
            shutil.copy2(os.path.join(dirpath, name), os.path.join(target, name))
    os.makedirs(os.path.join(STAGE_GAME, 'engine'), exist_ok=True)
    shutil.copy2(os.path.join(DIST, 'TinyLuaPhysics2D.lua'), os.path.join(STAGE_GAME, 'engine', 'standard.lua'))
    shutil.copy2(os.path.join(DIST, 'TinyLuaPhysics2DMinified.lua'), os.path.join(STAGE_GAME, 'engine', 'minified.lua'))

def make_love():
    os.makedirs(BUILD, exist_ok=True)
    clean(LOVE_PATH)
    with zipfile.ZipFile(LOVE_PATH, 'w', compression=zipfile.ZIP_DEFLATED, compresslevel=9) as zf:
        for dirpath, dirnames, filenames in os.walk(STAGE_GAME):
            dirnames.sort()
            for name in sorted(filenames):
                full = os.path.join(dirpath, name)
                arc = os.path.relpath(full, STAGE_GAME).replace(os.sep, '/')
                zf.write(full, arc)
    print('love:', LOVE_PATH, os.path.getsize(LOVE_PATH))

def make_standalone():
    clean(STAGE_OUT)
    os.makedirs(STAGE_OUT)
    love_exe = os.path.join(LOVE, 'love.exe')
    fused = os.path.join(STAGE_OUT, 'TinyLuaPhysics2D-Playground.exe')
    shutil.copy2(love_exe, fused)
    ico_path = os.path.join(BUILD, 'TinyLuaPhysics2D-Playground.ico')
    icon_sizes = embed_icon(fused, os.path.join(APP, 'assets', 'icon.png'), ico_path)
    groups, icons = verify_icon(fused)
    if not groups or not icons:
        raise SystemExit('icon embedding verification failed')
    print('icon:', icon_sizes, 'sizes,', len(groups), 'group(s),', len(icons), 'image resource(s)')
    with open(fused, 'ab') as out:
        out.write(open(LOVE_PATH, 'rb').read())
    for dll in DLLS:
        src = os.path.join(LOVE, dll)
        if not os.path.exists(src):
            raise SystemExit('missing LOVE runtime: ' + dll)
        shutil.copy2(src, os.path.join(STAGE_OUT, dll))
    for name in ('license.txt', 'readme.txt'):
        src = os.path.join(LOVE, name)
        if os.path.exists(src):
            shutil.copy2(src, os.path.join(STAGE_OUT, 'LOVE-' + name))
    # project license plus every tracked markdown document, originals unchanged, paths preserved
    license_src = os.path.join(ROOT, 'LICENSE')
    if os.path.exists(license_src):
        shutil.copy2(license_src, os.path.join(STAGE_OUT, 'LICENSE'))
    ofl_src = os.path.join(ROOT, 'love-playground', 'fonts', 'OFL.txt')
    if os.path.exists(ofl_src):
        shutil.copy2(ofl_src, os.path.join(STAGE_OUT, 'OFL-NotoSansSC.txt'))
    md_files = []
    try:
        out = subprocess.check_output(['git', 'ls-files', '*.md'], cwd=ROOT, text=True)
        md_files = [line.strip() for line in out.splitlines() if line.strip()]
    except Exception:
        for dirpath, dirnames, filenames in os.walk(ROOT):
            dirnames[:] = [d for d in dirnames if d not in ('.git', '.tools', '.planning', '.plan-mode')]
            for name in filenames:
                if name.endswith('.md'):
                    md_files.append(os.path.relpath(os.path.join(dirpath, name), ROOT).replace(os.sep, '/'))
    for rel in md_files:
        rel = rel.replace('\\', '/')
        if rel.startswith('README-Playground'):
            continue
        src = os.path.join(ROOT, rel)
        if os.path.isfile(src):
            dst = os.path.join(STAGE_OUT, *rel.split('/'))
            os.makedirs(os.path.dirname(dst), exist_ok=True)
            shutil.copy2(src, dst)
    quickstart = '\n'.join([
        'TinyLuaPhysics2D Physics Playground v' + VERSION + ' (Windows 64-bit, standalone)',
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
        'save directory and are sandboxed: they call world.* and draw.* callbacks (update, render,',
        'colliderBegin/collider/colliderEnd, triggerBegin/trigger/triggerEnd) and cannot access',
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
    with open(os.path.join(STAGE_OUT, 'README.txt'), 'w', encoding='utf-8', newline='\r\n') as f:
        f.write(quickstart)
    # Cleanup build artifacts to a clean copy and publish to dist
    clean(OUT_DIR)
    shutil.copytree(STAGE_OUT, OUT_DIR)
    clean(ZIP_PATH)
    with zipfile.ZipFile(ZIP_PATH, 'w', compression=zipfile.ZIP_DEFLATED, compresslevel=9) as zf:
        for dirpath, dirnames, filenames in os.walk(OUT_DIR):
            dirnames.sort()
            for name in sorted(filenames):
                full = os.path.join(dirpath, name)
                arc = os.path.join(OUT_NAME, os.path.relpath(full, OUT_DIR)).replace(os.sep, '/')
                zf.write(full, arc)
    print('standalone:', OUT_DIR)
    print('zip:', ZIP_PATH, os.path.getsize(ZIP_PATH))
    print('version:', VERSION)

copy_app()
make_love()
make_standalone()
