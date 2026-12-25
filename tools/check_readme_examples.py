#!/usr/bin/env python3
"""Run every fenced Lua example in the tracked READMEs and fail on any error."""
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
local_deps = ROOT / '.tools' / 'py'
if local_deps.is_dir():
    sys.path.insert(0, str(local_deps))

from lupa import LuaRuntime  # noqa: E402

README_FILES = ['README.md', 'README_ZhCn.md']

def main():
    failed = 0
    for name in README_FILES:
        path = ROOT / name
        print('===', name, '===')
        blocks = re.findall(r'```lua\r?\n(.*?)```', path.read_text(encoding='utf-8'), re.S)
        for i, code in enumerate(blocks):
            rt = LuaRuntime(unpack_returned_tuples=True)
            out = []
            rt.globals().pyprint = lambda *a: out.append(' '.join(str(x) for x in a))
            code = code.replace('print(', 'pyprint(')
            try:
                rt.execute(code)
                print(f'block {i}: OK', ' | '.join(out)[:200])
            except Exception as exc:  # report all blocks, then exit nonzero
                failed += 1
                print(f'block {i}: FAIL {type(exc).__name__}: {exc}')
    if failed:
        print(f'FAILED: {failed} README example block(s).')
        return 1
    print('OK: all README Lua examples passed.')
    return 0

if __name__ == '__main__':
    sys.exit(main())
