#!/usr/bin/env python3
"""Static and bytecode audits for TinyLuaPhysics.

1. Scans all src/ parts for references to undefined TLP2D_* identifiers.
2. Compiles the built dist/TinyLuaPhysics2D.lua and dist/TinyLuaPhysics2DMinified.lua
   with LuaJIT 2.1 and scans every
   prototype for global reads (GGET) and writes (GSET). The engine must not
   write any globals and may only read globals available in the WOS mod
   sandbox, where undeclared global writes raise at runtime.
"""
import pathlib
import re
import sys
from collections import Counter

HERE = pathlib.Path(__file__).resolve().parent
REPO_ROOT = HERE.parent
local_deps = REPO_ROOT / '.tools' / 'py'
if local_deps.is_dir():
    sys.path.insert(0, str(local_deps))

from parts import PARTS, SRC_DIR  # noqa: E402

# Globals available to default-permission WOS mod scripts (ScriptLoader.lua).
WOS_ALLOWED_GLOBALS = {
    'assert', 'error', 'ipairs', 'next', 'pairs', 'pcall', 'select',
    'setmetatable', 'tonumber', 'tostring', 'type', 'unpack', 'xpcall',
    '_G', 'require', 'print', 'script', 'log',
    'string', 'utf8', 'math', 'table', 'bit',
}

SCANNER_LUA = r'''
local ffi = require("ffi")
local bit = require("bit")
local band, shr = bit.band, bit.rshift
local jutil = require("jit.util")
local funcinfo, funcbc, funck = jutil.funcinfo, jutil.funcbc, jutil.funck
local sub = string.sub
local bcnames = "ISLT  ISGE  ISLE  ISGT  ISEQV ISNEV ISEQS ISNES ISEQN ISNEN ISEQP ISNEP ISTC  ISFC  IST   ISF   ISTYPEISNUM MOV   NOT   UNM   LEN   ADDVN SUBVN MULVN DIVVN MODVN ADDNV SUBNV MULNV DIVNV MODNV ADDVV SUBVV MULVV DIVVV MODVV POW   CAT   KSTR  KCDATAKSHORTKNUM  KPRI  KNIL  UGET  USETV USETS USETN USETP UCLO  FNEW  TNEW  TDUP  GGET  GSET  TGETV TGETS TGETB TGETR TSETV TSETS TSETB TSETM TSETR CALLM CALL  CALLMTCALLT ITERC ITERN VARG  ISNEXTRETM  RET   RET0  RET1  FORI  JFORI FORL  IFORL JFORL ITERL IITERLJITERLLOOP  ILOOP JLOOP JMP   FUNCF IFUNCFJFUNCFFUNCV IFUNCVJFUNCVFUNCC FUNCCW"
local results = {}
local visited = {}
local function walk(proto)
  if visited[proto] then return end
  visited[proto] = true
  local info = funcinfo(proto)
  local loc = tostring(info.loc) .. "-" .. tostring(info.lastlinedefined)
  for n = -1, -1000000000, -1 do
    local k = funck(proto, n)
    if not k then break end
    if type(k) == "proto" then walk(k) end
  end
  for pc = 1, 1000000000 do
    local ins, m = funcbc(proto, pc)
    if not ins then break end
    local mb, mc = band(m, 120), band(m, 1920)
    local oidx = 6 * band(ins, 255)
    local op = sub(bcnames, oidx + 1, oidx + 6)
    if op == "GGET  " or op == "GSET  " then
      local d = shr(ins, 16)
      if mb ~= 0 then d = band(d, 255) end
      local kc
      if mc == 1280 then
        kc = funck(proto, -d - 1)
      elseif mc == 1152 then
        kc = funck(proto, d)
      else
        kc = "mc=" .. tostring(mc) .. " d=" .. tostring(d)
      end
      results[#results + 1] = string.format("%s|%s|%d|%s", op, loc, pc, tostring(kc))
    end
  end
end
function __auditChunk(chunk)
  results = {}
  visited = {}
  walk(chunk)
  return table.concat(results, "\n")
end
'''


def audit_undefined_tlp2d(source):
    defined = set(re.findall(r'^local\s+(?:function\s+)?([A-Za-z_][A-Za-z0-9_]*)', source, re.M))
    defined |= set(re.findall(r'^local\s+([A-Za-z_][A-Za-z0-9_]*)\s*=', source, re.M))
    defined |= set(re.findall(r'^\s*function\s+([A-Za-z_][A-Za-z0-9_]*)\s*\(', source, re.M))
    refs = set()
    lines = []
    for lineno, raw in enumerate(source.splitlines(), 1):
        # Strip line comments for this identifier check; the bytecode audit
        # covers real compiled references.
        code = raw.split('--', 1)[0]
        for match in re.finditer(r'\b(TLP2D_[A-Za-z0-9_]+)\b', code):
            refs.add(match.group(1))
            lines.append((lineno, match.group(1), raw.strip()[:140]))
    missing = sorted(refs - defined)
    return missing, lines


def audit_bytecode(engine_source):
    import lupa
    rt = lupa.luajit21.LuaRuntime(unpack_returned_tuples=True)
    rt.execute(SCANNER_LUA)
    load_chunk = rt.eval('function(src) local f, e = loadstring(src, "@TinyLuaPhysics2D.lua"); if not f then error(e) end; return f end')
    chunk = load_chunk(engine_source)
    report = str(rt.globals().__auditChunk(chunk) or '')
    reads = []
    writes = []
    for line in report.splitlines():
        op, proto, pc, name = (line.split('|', 3) + [''] * 4)[:4]
        op = op.strip()
        entry = (proto, pc, name)
        if op == 'GSET':
            writes.append(entry)
        elif op == 'GGET':
            reads.append(entry)
    return reads, writes


def main():
    sources = [(SRC_DIR / name).read_text(encoding='utf-8') for name in PARTS]
    source = '\n'.join(sources)
    failed = False

    missing, lines = audit_undefined_tlp2d(source)
    print('UNDEFINED TLP2D_ identifiers:', missing)
    for lineno, name, text in lines:
        if name in missing:
            print(f'  src line {lineno}: {name}: {text}')
    if missing:
        failed = True

    for label, engine_rel in [('standard', 'dist/TinyLuaPhysics2D.lua'), ('minified', 'dist/TinyLuaPhysics2DMinified.lua')]:
        engine_path = REPO_ROOT / engine_rel
        engine_source = engine_path.read_text(encoding='utf-8')
        try:
            reads, writes = audit_bytecode(engine_source)
        except Exception as exc:
            print(f'Bytecode audit unavailable ({label}): {type(exc).__name__}: {exc}')
            return 1
        print(f'Bytecode audit {label} ({engine_rel}, LuaJIT 2.1): GSET={len(writes)}, GGET={len(reads)}')
        if writes:
            failed = True
            print('  Unintended global writes (would fail in WOS sandbox):')
            for proto, pc, name in writes:
                print(f'    GSET {name} at {proto} pc={pc}')
        disallowed = []
        for proto, pc, name in reads:
            if name not in WOS_ALLOWED_GLOBALS:
                disallowed.append((proto, pc, name))
        counts = Counter(name for _, _, name in reads)
        print('  GGET names:', ', '.join(f'{k}={v}' for k, v in sorted(counts.items())))
        if disallowed:
            failed = True
            print('  Global reads unavailable in the WOS sandbox:')
            for proto, pc, name in disallowed:
                print(f'    GGET {name} at {proto} pc={pc}')
    if not failed:
        print('OK: no undefined helpers, no global writes, all global reads are WOS-whitelisted in both builds.')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
