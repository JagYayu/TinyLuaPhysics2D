import fs from 'node:fs';
import path from 'node:path';
async function loadLuau() {
  const candidates = ['luau-web', '../.tools/luau-web/package/src/index.js'];
  let lastError;
  for (const specifier of candidates) {
    try { return await import(specifier); } catch (error) { lastError = error; }
  }
  throw lastError;
}
const { LuauState } = await loadLuau();

const [enginePath, frameworkPath, testPath, shimPath] = process.argv.slice(2);
for (const p of [enginePath, frameworkPath, testPath]) {
  if (!p || !fs.existsSync(p)) {
    process.stdout.write(JSON.stringify({ error: `missing input file: ${p}` }) + '\n');
    process.exit(1);
  }
}

let engineSource = fs.readFileSync(enginePath, 'utf8');
const frameworkSource = fs.readFileSync(frameworkPath, 'utf8');
let testSource = fs.readFileSync(testPath, 'utf8');

// Compile engine, framework and the test into ONE Luau chunk. Loading the
// engine separately and passing its table back through the JS bridge turns
// the table into a read-only proxy, which hides real JavaScript-side mutation
// behavior from the tests.
const marker = /^local T = \.\.\.\s*$/m;
if (!marker.test(testSource)) {
  process.stdout.write(JSON.stringify({ error: `test file lacks 'local T = ...' prologue: ${testPath}` }) + '\n');
  process.exit(1);
}
testSource = testSource.replace(marker, '-- T is supplied by the combined-chunk harness');

let shimSource = '';
if (shimPath && fs.existsSync(shimPath)) {
  shimSource = fs.readFileSync(shimPath, 'utf8');
  if (!marker.test(shimSource)) {
    process.stdout.write(JSON.stringify({ error: `shim file lacks 'local T = ...' prologue: ${shimPath}` }) + '\n');
    process.exit(1);
  }
  shimSource = shimSource.replace(marker, 'local T = TLP2D');
}

const combined = [
  '-- TinyLuaPhysics Luau test chunk: engine + framework + test file',
  'local function __engineChunk(...)',
  engineSource,
  'end',
  'local TLP2D = __engineChunk()',
  'local function __frameworkChunk()',
  frameworkSource,
  'end',
  'local T = __frameworkChunk()',
  ...(shimSource ? ['local function __legacyShimChunk(TLP2D)', shimSource, 'end', '__legacyShimChunk(TLP2D)'] : []),
  'local function __testChunk()',
  testSource,
  'end',
  '__testChunk()',
  'local __passed, __failed, __details, __skipped = T.run()',
  'return __passed, __failed, __details, __skipped',
].join('\n');

const state = await LuauState.createAsync();
try {
  const fn = state.loadstring(combined, 'TinyLuaPhysics2D.luau', true);
  const result = await fn();
  const values = Array.isArray(result) ? result : [result];
  process.stdout.write(JSON.stringify({ passed: Number(values[0] ?? 0), failed: Number(values[1] ?? 0), skipped: Number(values[3]), details: String(values[2] ?? '') }) + '\n');
} catch (error) {
  process.stdout.write(JSON.stringify({ error: error && error.stack ? error.stack : String(error) }) + '\n');
  process.exitCode = 1;
} finally {
  state.destroy();
}
