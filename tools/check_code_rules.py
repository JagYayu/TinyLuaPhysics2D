#!/usr/bin/env python3
"""Static checks for TinyLuaPhysics2D v0.10.1 source rules.

The engine sources live in src/part*.lua and are concatenated by
build.py. These checks guard rules that are easy to regress during refactors:
flat internal modules, the worldInternal private namespace, explicit OO methods,
no removed world-level OO factories, and no duplicated noop helper.
"""
import pathlib
import re
import sys

HERE = pathlib.Path(__file__).resolve().parent
REPO_ROOT = HERE.parent
from parts import PARTS, SRC_DIR  # noqa: E402

RULES = [
    ('worldState identifier', re.compile(r'\bworldState\b')),
    ('nested physicsInternal table access', re.compile(r'\bphysicsInternal\.[A-Za-z_][A-Za-z0-9_]*\s*[.:]\s*[A-Za-z_]')),
    ('runtime OO method generator', re.compile(r'\b(?:bindWorldMethods|bindObjectMethods|bindMappedMethods)\b')),
    ('duplicate noop helper', re.compile(r'\blocal\s+function\s+noop\b')),
    ('removed WorldObject factory', re.compile(r'\bWorldObject[.:](?:createCollider|createTrigger)\b')),
    ('removed copyVertices wrapper', re.compile(r'\bworldInternal\.copyVertices\b')),
    ('removed copyShapeData wrapper', re.compile(r'\bworldInternal\.copyShapeData\b')),
]


def strip_comments(line):
    return line.split('--', 1)[0]


def main():
    failures = []
    for name in PARTS:
        path = SRC_DIR / name
        for lineno, raw in enumerate(path.read_text(encoding='utf-8').splitlines(), 1):
            code = strip_comments(raw)
            for label, pattern in RULES:
                if pattern.search(code):
                    failures.append((name, lineno, label, raw.strip()[:160]))
    if failures:
        for name, lineno, label, text in failures:
            print(f'{name}:{lineno}: {label}: {text}')
        print(f'FAILED: {len(failures)} code-rule violation(s).')
        return 1
    print('OK: flat internal helpers, worldInternal naming, explicit OO methods, no removed wrappers.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
