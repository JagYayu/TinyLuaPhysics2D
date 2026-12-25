'use strict';
// Minify a Lua file with the exact engine used by the installed VS Code
// "Lua Minify" extension (informagico.vscode-lua-minify, default luamin flavour).
// Usage: node minify_lua.js <input.lua> <output.lua>
//        node minify_lua.js --stdin <output.lua>
const fs = require('fs');
const os = require('os');
const path = require('path');

function versionKey(name) {
  const match = name.match(/-(\d+(?:\.\d+)*)$/);
  return match ? match[1].split('.').map(Number) : [0];
}

function findLuamin() {
  const candidates = [];
  // Prefer the repository-pinned development dependency (npm ci).
  const repoModule = path.join(__dirname, '..', 'node_modules', 'luamin');
  if (fs.existsSync(path.join(repoModule, 'luamin.js'))) return require(repoModule);
  if (process.env.LUA_MINIFY_EXT_DIR) candidates.push(process.env.LUA_MINIFY_EXT_DIR);
  const home = os.homedir();
  for (const root of [path.join(home, '.vscode', 'extensions'), path.join(home, '.vscode-insiders', 'extensions')]) {
    if (!fs.existsSync(root)) continue;
    const dirs = fs.readdirSync(root)
      .filter((name) => name.startsWith('informagico.vscode-lua-minify-'))
      .sort((a, b) => {
        const va = versionKey(a), vb = versionKey(b);
        for (let i = 0; i < Math.max(va.length, vb.length); i++) {
          const diff = (va[i] || 0) - (vb[i] || 0);
          if (diff !== 0) return diff;
        }
        return 0;
      })
      .reverse();
    for (const dir of dirs) candidates.push(path.join(root, dir));
  }
  for (const dir of candidates) {
    const modulePath = path.join(dir, 'node_modules', 'luamin');
    if (fs.existsSync(path.join(modulePath, 'luamin.js'))) return require(modulePath);
  }
  throw new Error('luamin was not found. Run `npm ci` in the repository root, set LUA_MINIFY_EXT_DIR to a Lua Minify extension folder, or install the VS Code Lua Minify extension.');
}

const [inputPath, outputPath] = process.argv.slice(2);
if (!inputPath || !outputPath) {
  console.error('usage: node minify_lua.js <input.lua> <output.lua>');
  process.exit(2);
}

const fromStdin = inputPath === '--stdin';
const source = fromStdin ? fs.readFileSync(0, 'utf8') : fs.readFileSync(inputPath, 'utf8');
const luamin = findLuamin();
if (typeof luamin.minify !== 'function') throw new Error('luamin module does not expose minify()');
const minified = luamin.minify(source);
if (typeof minified !== 'string' || minified.length === 0) throw new Error('Lua Minify produced no output');
fs.writeFileSync(outputPath, minified, 'utf8');
const inputLabel = fromStdin ? 'stdin' : path.basename(inputPath);
console.log(`minified ${inputLabel} -> ${path.basename(outputPath)} (${Buffer.byteLength(source, 'utf8')} -> ${Buffer.byteLength(minified, 'utf8')} bytes)`);
