"""Run LÖVE source tests without touching application data. Windows, LÖVE 11.5."""
import argparse
import os
import re
from pathlib import Path
import shutil
import subprocess
import tempfile

from manifest import ROOT, copy_manifest, make_love


SOURCE_SUITES = ('regression', 'render', 'profile')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--build', choices=['standard', 'minified'], action='append')
    parser.add_argument('--suite', choices=['smoke', 'selftest', *SOURCE_SUITES], action='append')
    parser.add_argument('--archive', action='store_true', help='run smoke/selftest on the staged .love instead')
    args = parser.parse_args()
    if args.archive and set(SOURCE_SUITES).intersection(args.suite or []):
        parser.error('regression, render and profile use custom source entry points')
    love = (Path(os.environ.get('LOVE_DIR', ROOT / '.tools/love')) / 'lovec.exe').resolve(strict=True)
    (ROOT / '.tools').mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='tlp-check-', dir=ROOT / '.tools') as tmp:
        base = Path(tmp)
        if args.archive:
            app = make_love(base)
            identity = 'TinyLuaPhysicsPlayground'
            suites = ['smoke', 'selftest']
        else:
            suites = ['smoke', 'selftest', 'regression', 'render']
            app = base / 'love-playground'
            copy_manifest('playground_files.txt', ROOT / 'love-playground', app)
            (base / 'dist').mkdir()
            for name in ['TinyLuaPhysics2D.lua', 'TinyLuaPhysics2DMinified.lua']:
                shutil.copyfile(ROOT / 'dist' / name, base / 'dist' / name)
            conf = app / 'conf.lua'
            text = conf.read_text('utf-8')
            identity = 'TLP2D-' + base.name
            original = 't.identity = "TinyLuaPhysicsPlayground"'
            if text.count(original) != 1:
                raise RuntimeError('Check save identity before running')
            text = text.replace(original, f't.identity = "{identity}"')
            conf.write_text(text.replace('t.window.resizable = true', 't.window.resizable = true\n\tt.window.visible = false'), encoding='utf-8')
        trajectories = {}
        for build in args.build or ['standard', 'minified']:
            for suite in args.suite or suites:
                data = base / build / suite
                saved = data / 'LOVE' / identity
                saved.mkdir(parents=True)
                sentinel = saved / 'playground_slot_1.world'
                sentinel.write_bytes(b'existing user slot')
                redirect = data / 'redirect'
                redirect.mkdir()
                redirect_slot = redirect / sentinel.name
                redirect_slot.write_bytes(b'redirected slot')
                if suite in SOURCE_SUITES:
                    main_lua = (ROOT / f'tests/playground_{suite}.lua').read_text('utf-8')
                    (app / 'main.lua').write_text(f'local BUILD = "{build}"\n' + main_lua, encoding='utf-8')
                elif not args.archive:
                    source = (ROOT / 'love-playground/main.lua').read_text('utf-8')
                    on_error = "\nfunction love.errorhandler(msg) print(debug.traceback(msg)) return function() return 1 end end\n"
                    (app / 'main.lua').write_text(source + on_error, encoding='utf-8')
                print('archive' if args.archive else 'source', build, suite, flush=True)
                result = subprocess.run([str(love), str(app), '--' + suite, '--engine=' + build, '--save-dir=' + str(redirect)],
                                        cwd=base, env=dict(os.environ, APPDATA=str(data)), timeout=240,
                                        creationflags=subprocess.CREATE_NO_WINDOW, stdout=subprocess.PIPE,
                                        stderr=subprocess.STDOUT, text=True, encoding='utf-8', errors='replace')
                output = result.stdout.strip()
                print(output, flush=True)
                if sentinel.read_bytes() != b'existing user slot' or redirect_slot.read_bytes() != b'redirected slot':
                    raise RuntimeError('Save isolation failed')
                result.check_returncode()
                if suite + ' OK' not in output:
                    raise RuntimeError('Missing suite completion message')
                if suite == 'profile':
                    match = re.search(r'^trajectory ([a-f0-9]{64})$', output, re.MULTILINE)
                    if not match:
                        raise RuntimeError('Missing trajectory digest')
                    trajectories[build] = match.group(1)
        if len(trajectories) > 1:
            if len(set(trajectories.values())) != 1:
                raise RuntimeError(f'Physics trajectories differ across builds: {trajectories}')
            print('Matched standard and minified trajectories')


if __name__ == '__main__':
    main()
