"""Check the current working tree. No rebuilding or publishing in place."""
import argparse
from pathlib import Path
import os
import shutil
import subprocess
import sys
import tempfile

from build import REPO_ROOT as ROOT, find_stylua


def run(*args):
    print('+', *(str(arg) for arg in args), flush=True)
    subprocess.run(args, cwd=ROOT, check=True, env=dict(os.environ, PYTHONUTF8='1'))


def check_luals():
    bundled = ROOT / '.tools/lua-language-server/bin/lua-language-server.exe'
    exe = os.environ.get('LUALS') or shutil.which('lua-language-server') or bundled
    with tempfile.TemporaryDirectory(dir=ROOT / 'dist') as tmp:
        path = Path(tmp) / 'standard'
        path.mkdir()
        shutil.copyfile(ROOT / 'dist/TinyLuaPhysics2D.lua', path / 'TinyLuaPhysics2D.lua')
        run(exe, '--check=' + str(path), '--checklevel=Hint', '--check_format=pretty',
            '--logpath=' + str(Path(tmp) / 'logs'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--quick', action='store_true', help='focus on new Lua 5.4 reliability tests')
    parser.add_argument('--luals', action='store_true', help='require a clean standard-file LuaLS check')
    parser.add_argument('--playground', action='store_true', help='run isolated source suites on Windows')
    parser.add_argument('--package', action='store_true', help='check a temporary standalone package on Windows')
    args = parser.parse_args()
    python = sys.executable
    run(python, 'tools/build.py', '--check')
    run('node', 'tests/test_minification.js')
    run(find_stylua(), '--check', 'dist/TinyLuaPhysics2D.lua')
    for script in ('tools/check_code_rules.py', 'tools/check_globals.py',
                   'tools/check_readme_examples.py', 'tests/test_tooling.py'):
        run(python, script)
    if args.luals:
        check_luals()
    focus = ['--runtime', 'lua54', '--test', 'test_reliability'] if args.quick else []
    run(python, 'tests/run_tests.py', *focus)
    if args.playground:
        run(python, 'tools/test_playground.py')
    if args.package:
        run(python, 'tools/package_playground.py', '--check')


if __name__ == '__main__':
    main()
