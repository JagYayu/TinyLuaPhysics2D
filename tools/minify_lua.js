'use strict';
// Minify the formatted standard Lua file, then check the output syntax tree.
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
  if (fs.existsSync(path.join(repoModule, 'luamin.js'))) return require.resolve(repoModule);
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
    if (fs.existsSync(path.join(modulePath, 'luamin.js'))) return require.resolve(modulePath);
  }
  throw new Error('luamin was not found. Run `npm ci` in the repository root, set LUA_MINIFY_EXT_DIR to a Lua Minify extension folder, or install the VS Code Lua Minify extension.');
}

// Luamin can drop grouping on the right of + or *. Floating-point arithmetic
// is order-sensitive. Check the parsed operations before writing a build.
function checkStructure(original, packed, line = 1) {
  if (original === packed) return;
  function fail() {
    throw new Error('Lua minification changed the expression or statement at standard line ' +
      line + '. Keep grouped arithmetic in a separate local.');
  }
  if (!original || !packed || typeof original !== 'object' || typeof packed !== 'object') fail();
  if (original.loc) line = original.loc.start.line;
  if (Array.isArray(original)) {
    if (!Array.isArray(packed) || original.length !== packed.length) fail();
    for (let i = 0; i < original.length; ++i) checkStructure(original[i], packed[i], line);
    return;
  }
  if (original.type !== packed.type) fail();
  for (const key of Object.keys(original)) {
    if (key === 'loc' || key === 'globals') continue;
    // Grouping of these nodes is encoded by the tree. For function calls
    // parentheses can also change how many return values reach the caller.
    if (key === 'inParens' && (original.type === 'BinaryExpression' ||
        original.type === 'LogicalExpression' || original.type === 'UnaryExpression')) continue;
    if (key === 'name' && original.type === 'Identifier' && original.isLocal && packed.isLocal) continue;
    checkStructure(original[key], packed[key], line);
  }
}

// Use the parser shipped with the selected luamin, including extension installs.
const modulePath = findLuamin();
const luamin = require(modulePath);
const parser = require('node:module').createRequire(modulePath)('luaparse');
const parse = code => parser.parse(code, { comments: false, scope: true, locations: true });

function minifyChecked(source) {
  const original = parse(source);
  const minified = luamin.minify(original);
  if (typeof minified !== 'string' || !minified.length) throw new Error('Lua Minify produced no output');
  checkStructure(original, parse(minified));
  return minified;
}

module.exports = { checkStructure, parse, minifyChecked };

if (require.main === module) {
  const [inputPath, outputPath] = process.argv.slice(2);
  if (!inputPath || !outputPath) {
    console.error('usage: node minify_lua.js <input.lua> <output.lua>');
    process.exit(2);
  }

  const fromStdin = inputPath === '--stdin';
  const source = fromStdin ? fs.readFileSync(0, 'utf8') : fs.readFileSync(inputPath, 'utf8');
  const minified = minifyChecked(source);
  fs.writeFileSync(outputPath, minified, 'utf8');
  const inputLabel = fromStdin ? 'stdin' : path.basename(inputPath);
  console.log(`minified ${inputLabel} -> ${path.basename(outputPath)} (${Buffer.byteLength(source, 'utf8')} -> ${Buffer.byteLength(minified, 'utf8')} bytes)`);
}
