#!/usr/bin/env python3
"""Multi-runtime test runner for TinyLuaPhysics.

Requires Lupa (`pip install -r requirements-dev.txt`, or Lupa importable) and Node.js with luau-web (`npm ci`). Loads a fresh Lua
runtime for every test file so module state cannot leak between tests.
"""
import argparse
import json
import pathlib
import shutil
import subprocess
import sys
import time

HERE = pathlib.Path(__file__).resolve().parent
DEV_ROOT = HERE
REPO_ROOT = HERE.parent
local_deps = REPO_ROOT / '.tools' / 'py'
if local_deps.is_dir():
    sys.path.insert(0, str(local_deps))
import lupa  # noqa: E402

RUNTIME_NAMES = ['lua51', 'lua52', 'lua53', 'lua54', 'lua55', 'luajit20', 'luajit21']
LUAU_RUNTIME_NAME = 'luau'
WOS_RUNTIME_NAME = 'wos-luajit21'
ALL_RUNTIMES = RUNTIME_NAMES + [LUAU_RUNTIME_NAME, WOS_RUNTIME_NAME]
ENGINE_BUILDS = {
    'standard': ('dist/TinyLuaPhysics2D.lua', (REPO_ROOT / 'dist' / 'TinyLuaPhysics2D.lua').read_text(encoding='utf-8')),
    'minified': ('dist/TinyLuaPhysics2DMinified.lua', (REPO_ROOT / 'dist' / 'TinyLuaPhysics2DMinified.lua').read_text(encoding='utf-8')),
}
FRAMEWORK_SOURCE = (HERE / 'framework.lua').read_text(encoding='utf-8')
LEGACY_SHIM_PATH = HERE / 'legacy_v06.lua'
LEGACY_SHIM_SOURCE = LEGACY_SHIM_PATH.read_text(encoding='utf-8')
LEGACY_TEST_FILES = {
    'test_broadphase.lua', 'test_collision.lua', 'test_config.lua',
    'test_oo.lua', 'test_physics.lua',
    'test_sleep.lua', 'test_solver.lua', 'test_stability.lua', 'test_stress.lua',
    'test_timestep.lua', 'test_world.lua',
}


def uses_legacy_shim(test_path):
    return test_path.name in LEGACY_TEST_FILES

LOADER_LUA = "function(src) local loader = loadstring or load; local chunk, err = loader(src, 'TinyLuaPhysics2D.lua'); if not chunk then error(err) end; _G.TLP2D = chunk(); return _G.TLP2D end"
RUN_CHUNK_LUA = "function(code, name, T) local loader = loadstring or load; local chunk, err = loader(code, '@' .. name); if not chunk then error(err) end; return chunk(T) end"

# Mirrors the NecroDancer: Synchrony (WOS) mod sandbox closely enough to catch
# regressions normal Lua never notices: undeclared global writes throw, omitted
# globals throw on read, privileged globals/libraries are absent, Proxy's
# finalizer receives a newproxy sentinel userdata, and LJBuffer is used through
# require. Proxy finalizer errors are collected instead of printed so they fail
# the run deterministically.
WOS_SANDBOX_LUA = r'''
local real = _G
local allowed = {
  assert=true, error=true, ipairs=true, next=true, pairs=true, pcall=true,
  select=true, setmetatable=true, tonumber=true, tostring=true, type=true,
  unpack=true, xpcall=true,
}
local libs = { string=string, utf8=utf8, math=math, table=table, bit=bit }
local scriptGlobal = { name = "TinyLuaPhysics2D", fullName = "PhysicsEngineTesting.TinyLuaPhysics2D" }
local logGlobal = {}
local loaded = {}
local proxyErrors = {}

local function requireStub(name)
  if loaded[name] ~= nil then return loaded[name] end
  if name == "system.utils.serial.LJBuffer" then
    local sb = require("string.buffer")
    loaded[name] = {
      encode = function(t) return sb.encode(t) end,
      decode = function(s) return sb.decode(s) end,
    }
    return loaded[name]
  end
  if name == "system.utils.Proxy" then
    local newproxy = real.newproxy
    local getmetatable = real.getmetatable
    local setmetatable = real.setmetatable
    loaded[name] = {
      setMetatable = function(tbl, metatable)
        local instance = newproxy(true)
        local finalizer = metatable.__gc
        getmetatable(instance).__gc = function(sentinel)
          if finalizer == nil then return end
          local ok, err = pcall(finalizer, sentinel)
          if not ok then
            proxyErrors[#proxyErrors + 1] = tostring(err)
          end
        end
        metatable[instance] = true
        return setmetatable(tbl, metatable)
      end,
    }
    return loaded[name]
  end
  error("unknown module " .. tostring(name))
end

function __wosLoadEngine(code)
  local env = {}
  local function get(t, k)
    if k == "_G" then return t end
    if k == "script" then return scriptGlobal end
    if k == "log" then return logGlobal end
    if k == "print" then return print end
    if k == "require" then return requireStub end
    if allowed[k] then return real[k] end
    if libs[k] then return libs[k] end
    error("Attempt to access non-existent global variable '" .. tostring(k) .. "'", 2)
  end
  setmetatable(env, {
    __index = get,
    __newindex = function(t, k, v)
      error("Attempt to write to non-existent global variable '" .. tostring(k) .. "'", 2)
    end,
  })
  local fn, err = loadstring(code, "@TinyLuaPhysics2D.lua")
  if not fn then error(err) end
  setfenv(fn, env)
  local ok, result = pcall(fn)
  if not ok then error(result) end
  return result
end

function __wosProxyErrors()
  return proxyErrors
end
'''


def load_framework(rt):
    load_chunk = rt.eval(RUN_CHUNK_LUA)
    return load_chunk(FRAMEWORK_SOURCE, 'framework.lua', None)


def load_wos_engine(rt, engine_source):
    rt.execute(WOS_SANDBOX_LUA)
    loader = rt.eval('function(src) return __wosLoadEngine(src) end')
    return loader(engine_source)


def run_test_file(class_name, engine_name, test_path, verbose=False):
    if class_name == LUAU_RUNTIME_NAME:
        return run_luau_test_file(engine_name, test_path)
    engine_source = ENGINE_BUILDS[engine_name][1]
    if class_name == WOS_RUNTIME_NAME:
        mod = getattr(lupa, 'luajit21')
        rt = mod.LuaRuntime(unpack_returned_tuples=True)
        TLP2D = load_wos_engine(rt, engine_source)
        rt.globals().TLP2D = TLP2D
    else:
        rt = getattr(lupa, class_name).LuaRuntime(unpack_returned_tuples=True)
        rt.eval(LOADER_LUA)(engine_source)
        TLP2D = rt.eval('function() return TLP2D end')()
    T = load_framework(rt)
    code = test_path.read_text(encoding='utf-8')
    run_chunk = rt.eval(RUN_CHUNK_LUA)
    if uses_legacy_shim(test_path):
        run_chunk(LEGACY_SHIM_SOURCE, 'legacy_v06.lua', TLP2D)
    run_chunk(code, test_path.name, T)
    passed, failed, details, skipped = T.run()
    if class_name == WOS_RUNTIME_NAME:
        # Collect any wrapper finalizers left over from the test file before
        # inspecting Proxy finalizer failures.
        rt.eval("function() collectgarbage('collect'); collectgarbage('collect') end")()
        proxy_errors = list(rt.eval('function() return __wosProxyErrors() end')() or [])
        if proxy_errors:
            passed = int(passed)
            failed = int(failed) + len(proxy_errors)
            extra = '\n'.join(f'WOS Proxy finalizer error: {e}' for e in proxy_errors)
            details = '\n'.join(x for x in [str(details or ''), extra] if x)
    return int(passed), int(failed), str(details or ''), int(skipped)


def run_luau_test_file(engine_name, test_path):
    """Run one test file inside the Luau WASM VM via the Node bridge.

    Engine, framework and test are compiled into one Luau chunk so the test
    code sees the real mutable engine tables instead of the read-only proxy
    the JavaScript bridge creates for tables passed across the boundary.
    """
    node = shutil.which('node')
    if not node:
        raise RuntimeError('Node.js executable not found (required for Luau tests)')
    helper = HERE / 'run_luau.mjs'
    engine_path = REPO_ROOT / ENGINE_BUILDS[engine_name][0]
    shim_args = [str(LEGACY_SHIM_PATH)] if uses_legacy_shim(test_path) else []
    proc = subprocess.run(
        [node, str(helper), str(engine_path), str(HERE / 'framework.lua'), str(test_path)] + shim_args,
        cwd=str(REPO_ROOT), capture_output=True, text=True, encoding='utf-8', timeout=180,
    )
    payload = None
    for line in reversed([line for line in proc.stdout.splitlines() if line.strip()]):
        try:
            payload = json.loads(line)
            break
        except json.JSONDecodeError:
            continue
    if payload is None:
        raise RuntimeError(
            f'Luau harness produced no JSON result (exit {proc.returncode}): '
            f'{proc.stdout[-500:]} {proc.stderr[-500:]}'
        )
    if 'error' in payload:
        raise RuntimeError(f"Luau harness error: {payload['error']}")
    if proc.returncode != 0 and int(payload.get('failed', 0)) == 0:
        raise RuntimeError(f'Luau harness exited with code {proc.returncode}')
    return int(payload.get('passed', 0)), int(payload.get('failed', 0)), str(payload.get('details', '')), int(payload['skipped'])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--runtime', action='append', default=None, help='runtime name (repeatable)')
    parser.add_argument('--test', default=None, help='only test files whose name contains this substring')
    parser.add_argument('--engine', choices=['standard', 'minified', 'both'], default='both',
                        help='engine build(s) to test (default: both)')
    parser.add_argument('--verbose', '-v', action='store_true')
    args = parser.parse_args()
    runtimes = args.runtime or ALL_RUNTIMES
    engines = ['standard', 'minified'] if args.engine == 'both' else [args.engine]
    test_files = sorted(HERE.glob('test_*.lua'))
    if args.test:
        test_files = [p for p in test_files if args.test in p.name]
    if not test_files:
        print('No test files found')
        return 2
    total_pass = total_skip = 0
    total_fail = 0
    failures = []
    started = time.time()
    for engine_name in engines:
        for runtime_name in runtimes:
            if runtime_name == LUAU_RUNTIME_NAME:
                if not shutil.which('node'):
                    print(f'== [{engine_name}] {runtime_name}: MISSING Node.js runtime ==')
                    failures.append((engine_name, runtime_name, '<runtime>', 'Node.js not available'))
                    total_fail += 1
                    continue
                print(f'== [{engine_name}] {runtime_name} (luau-web WASM, combined-chunk harness) ==')
            elif runtime_name == WOS_RUNTIME_NAME:
                if not hasattr(lupa, 'luajit21'):
                    print(f'== [{engine_name}] {runtime_name}: MISSING runtime ==')
                    failures.append((engine_name, runtime_name, '<runtime>', 'runtime not available'))
                    total_fail += 1
                    continue
                print(f'== [{engine_name}] {runtime_name} (strict NecroDancer/WOS sandbox) ==')
                if not hasattr(lupa.luajit21, 'LuaRuntime'):
                    print('  WARNING: string.buffer/LJBuffer unavailable in host LuaJIT runtime')
            else:
                if not hasattr(lupa, runtime_name):
                    print(f'== [{engine_name}] {runtime_name}: MISSING runtime ==')
                    failures.append((engine_name, runtime_name, '<runtime>', 'runtime not available'))
                    total_fail += 1
                    continue
                print(f'== [{engine_name}] {runtime_name} ==')
            for test_path in test_files:
                try:
                    passed, failed, details, skipped = run_test_file(runtime_name, engine_name, test_path, args.verbose)
                except Exception as exc:  # load/runtime error counts as failure
                    total_fail += 1
                    msg = f'{type(exc).__name__}: {exc}'
                    failures.append((engine_name, runtime_name, test_path.name, msg))
                    print(f'  ERROR {test_path.name}: {msg}')
                    continue
                total_skip += skipped
                total_pass += passed
                total_fail += failed
                status = 'PASS' if failed == 0 else 'FAIL'
                print(f'  {status} {test_path.name}: {passed} passed, {failed} failed, {skipped} skipped')
                if failed:
                    for line in (details or '').splitlines():
                        print(f'    {line}')
                    failures.append((engine_name, runtime_name, test_path.name, details))
    elapsed = time.time() - started
    print()
    print(f'TOTAL: {total_pass} passed, {total_fail} failed, {total_skip} skipped in {elapsed:.2f}s across {len(engines) * len(runtimes)} runtime configuration(s) ({len(engines)} engine build(s) x {len(runtimes)} runtime(s)) and {len(test_files)} test file(s)')
    if failures:
        print('FAILED RUNS:')
        for engine_name, runtime_name, test_file, msg in failures:
            print(f'  [{engine_name}] {runtime_name} / {test_file}')
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
