import fs from 'node:fs';
async function loadLuau() {
  const candidates = ['luau-web', '../.tools/luau-web/package/src/index.js'];
  let lastError;
  for (const specifier of candidates) {
    try { return await import(specifier); } catch (error) { lastError = error; }
  }
  throw lastError;
}
const { LuauState } = await loadLuau();

const [enginePath, benchPath] = process.argv.slice(2);
for (const p of [enginePath, benchPath]) {
  if (!p || !fs.existsSync(p)) {
    process.stdout.write(JSON.stringify({ error: `missing input file: ${p}` }) + '\n');
    process.exit(1);
  }
}

let engineSource = fs.readFileSync(enginePath, 'utf8');
const benchSource = fs.readFileSync(benchPath, 'utf8');

// Run the engine and the benchmark in one Luau chunk so the benchmark sees the
// real mutable TLP2D table instead of a read-only JS bridge proxy.
const combined = [
  '-- TinyLuaPhysics2D Luau benchmark chunk: engine + benchmark suite',
  'local function __engineChunk(...)',
  engineSource,
  'end',
  'local TLP2D = __engineChunk()',
  'local function __benchChunk(...)',
  benchSource,
  'end',
  "return __benchChunk('luau')",
].join('\n');

const state = await LuauState.createAsync();
try {
  const fn = state.loadstring(combined, 'benchmark.luau', true);
  const result = await fn();
  const values = Array.isArray(result) ? result : [result];
  process.stdout.write(JSON.stringify({ report: String(values[0] ?? '') }) + '\n');
} catch (error) {
  process.stdout.write(JSON.stringify({ error: error && error.stack ? error.stack : String(error) }) + '\n');
  process.exitCode = 1;
} finally {
  state.destroy();
}
