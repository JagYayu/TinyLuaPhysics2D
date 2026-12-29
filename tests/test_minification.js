'use strict';

const assert = require('node:assert/strict');
const { checkStructure, parse, minifyChecked } = require('../tools/minify_lua');

function compare(source, packed) {
  checkStructure(parse(source), parse(packed));
}

compare('local delta = x - y\nreturn height + delta', 'local a=x-y;return height+a');
compare('return (x * y) + z', 'return x*y+z');
assert.throws(() => compare('return (a-b)+(c-d)', 'return a-b+c-d'), /standard line 1/);
assert.throws(() => compare('return a*(b*c)', 'return a*b*c'), /standard line 1/);
assert.throws(() => compare('return a+b', 'return a-b'), /standard line 1/);
assert.throws(() => compare('return 0.5', 'return 0.6'), /standard line 1/);
assert.throws(() => compare('return body.x', 'return body.y'), /standard line 1/);
const stable = 'local width,height=x1-x0,y1-y0\nreturn 2*(width+height)';
compare(stable, minifyChecked(stable));
console.log('OK: checked minification preserves grouped arithmetic and accepts local renaming.');
