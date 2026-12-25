#!/usr/bin/env python3
"""Run the reproducible TinyLuaPhysics benchmark suite under Lupa and Luau runtimes."""
import argparse
import datetime
import json
import pathlib
import shutil
import subprocess
import sys
import time

HERE = pathlib.Path(__file__).resolve().parent
REPO_ROOT = HERE.parent
local_deps = REPO_ROOT / '.tools' / 'py'
if local_deps.is_dir():
    sys.path.insert(0, str(local_deps))
import lupa  # noqa: E402

LUA_RUNTIME_NAMES = ['lua51', 'lua52', 'lua53', 'lua54', 'lua55', 'luajit20', 'luajit21']
RUNTIME_NAMES = LUA_RUNTIME_NAMES + ['luau']
CPU_NAME = 'Intel Core i5-10400F'
ENGINE_SOURCE = (REPO_ROOT / 'dist' / 'TinyLuaPhysics2D.lua').read_text(encoding='utf-8')
BENCH_SOURCE = (HERE / 'benchmark.lua').read_text(encoding='utf-8')
RUNNER_LUA = (
    "function(engineSrc, benchSrc, runtimeName) "
    "local loader = loadstring or load; "
    "local engine, err = loader(engineSrc, 'TinyLuaPhysics2D.lua'); if not engine then error(err) end; "
    "_G.TLP2D = engine(); "
    "local bench, berr = loader(benchSrc, 'benchmark.lua'); if not bench then error(berr) end; "
    "return bench(runtimeName) end"
)


def run_luau(engine_path, bench_path):
    node = shutil.which('node')
    if not node:
        raise RuntimeError('Node.js is required to run the Luau benchmark (luau-web)')
    result = subprocess.run(
        [node, str(HERE / 'benchmark_luau.mjs'), str(engine_path), str(bench_path)],
        capture_output=True, text=True, timeout=1800,
    )
    line = result.stdout.strip().splitlines()[-1] if result.stdout.strip() else ''
    if result.returncode != 0 or not line:
        raise RuntimeError(f'Luau benchmark failed: {line or result.stderr.strip()}')
    payload = json.loads(line)
    if 'error' in payload:
        raise RuntimeError(f"Luau benchmark failed: {payload['error']}")
    return payload['report']


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--runtime', action='append', default=None, help='runtime name (repeatable)')
    parser.add_argument('--output', default=None, help='write markdown report to this path')
    parser.add_argument('--cpu', default=CPU_NAME, help='host CPU label written to the report header')
    args = parser.parse_args()
    runtimes = args.runtime or RUNTIME_NAMES
    sections = []
    started_all = time.time()
    header = [
        '# TinyLuaPhysics benchmarks',
        '',
        f"Generated: {datetime.datetime.now().astimezone().isoformat(timespec='seconds')}",
        f"CPU: {args.cpu}",
        '',
        'Command: `python .tools/dev/tools/benchmark.py' + ''.join(f' --runtime {r}' for r in runtimes) + '`',
        '',
        'Times are Lua `os.clock()` CPU time inside each runtime process: Lua 5.1–5.5 and LuaJIT 2.0/2.1 are embedded through Lupa 2.8, and Luau runs in the `luau-web` WASM runtime inside Node.js. They are only comparable within one runtime on one machine. Peak drift/tilt are measured in a second deterministic run so metric collection does not pollute the timed run. Use these tables to compare solver iteration counts, body counts, broadphase modes and runtimes, not as absolute hardware scores. Results depend on the host CPU (default label `Intel Core i5-10400F`) and the bundled runtime versions.',
        '',
    ]
    for runtime_name in runtimes:
        print(f'running {runtime_name} ...', flush=True)
        if runtime_name == 'luau':
            report = run_luau(REPO_ROOT / 'dist' / 'TinyLuaPhysics2D.lua', DEV_ROOT / 'tools' / 'benchmark.lua')
            sections.append(str(report))
            continue
        if not hasattr(lupa, runtime_name) or not hasattr(getattr(lupa, runtime_name), 'LuaRuntime'):
            print(f'== {runtime_name}: MISSING runtime ==', file=sys.stderr)
            return 2
        rt = getattr(lupa, runtime_name).LuaRuntime()
        runner = rt.eval(RUNNER_LUA)
        report = runner(ENGINE_SOURCE, BENCH_SOURCE, runtime_name)
        sections.append(str(report))
    text = '\n'.join(header) + '\n\n'.join(sections) + '\n'
    if args.output:
        out_path = pathlib.Path(args.output)
        if not out_path.is_absolute():
            out_path = REPO_ROOT / out_path
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(text, encoding='utf-8')
        print(f'wrote {out_path}')
    else:
        print(text)
    print(f'benchmarks finished in {time.time() - started_all:.2f}s across {len(runtimes)} runtime(s)', file=sys.stderr)
    return 0


if __name__ == '__main__':
    sys.exit(main())
