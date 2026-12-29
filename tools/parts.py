#!/usr/bin/env python3
"""Single source of truth for engine source parts and repository paths."""
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
SRC_DIR = REPO_ROOT / 'src'
PARTS = [
    'part01.lua', 'part02.lua', 'part03.lua', 'part04.lua', 'part04b.lua',
    'part05a.lua', 'part05b.lua', 'part05_contacts.lua', 'part05_ccd.lua',
    'part05_step.lua', 'part05_restore.lua', 'part05c.lua', 'part05d.lua', 'part06.lua',
]

def read_parts():
    return [(name, (SRC_DIR / name).read_text(encoding='utf-8')) for name in PARTS]
