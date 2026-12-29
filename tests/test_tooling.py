"""Local release checks with only the Python standard library."""
from pathlib import Path
import json
import os
import re
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
import build
from manifest import entries, copy_manifest


class ToolingTests(unittest.TestCase):
    def test_failed_second_replace_restores_both_outputs(self):
        with tempfile.TemporaryDirectory(dir=ROOT / 'dist') as tmp:
            output = Path(tmp)
            stage = output / 'stage'
            stage.mkdir()
            for name in build.OUTPUTS:
                (output / name).write_bytes(b'previous')
                (stage / name).write_bytes(b'next')
            replace = os.replace

            def fail_second(src, dst):
                if src == stage / build.OUTPUTS[1]:
                    raise PermissionError('simulated locked file')
                replace(src, dst)

            with patch.object(build.os, 'replace', fail_second), self.assertRaises(PermissionError):
                build.publish(stage, output)
            for name in build.OUTPUTS:
                self.assertEqual((output / name).read_bytes(), b'previous')

    def test_manifests(self):
        for name, root in [('playground_files.txt', ROOT / 'love-playground'), ('release_files.txt', ROOT)]:
            self.assertTrue(list(entries(ROOT / 'tools' / name, root)))

    def test_only_listed_files_can_enter_stage(self):
        with tempfile.TemporaryDirectory(dir=ROOT / 'dist') as tmp:
            root = Path(tmp)
            (root / 'main.lua').write_bytes(b'game')
            (root / 'personal.lua').write_bytes(b'local')
            manifest = root / 'manifest.txt'
            manifest.write_text('main.lua\n', encoding='utf-8')
            copy_manifest(manifest, root, root / 'out')
            self.assertEqual([p.name for p in (root / 'out').iterdir()], ['main.lua'])
            for bad in ('../main.lua', '/main.lua', 'C:/main.lua', 'a\\main.lua', '.cache/x', '',
                        'missing.lua', 'main.lua\nMAIN.lua'):
                manifest.write_text(bad, encoding='utf-8')
                with self.subTest(bad=bad), self.assertRaises(ValueError):
                    list(entries(manifest, root))

    def test_locales(self):
        def unique(pairs):
            self.assertEqual(len(pairs), len(dict(pairs)), 'duplicate locale key')
            return dict(pairs)

        def read(locale):
            path = ROOT / 'love-playground/locale' / (locale + '.json')
            return json.loads(path.read_text('utf-8'), object_pairs_hook=unique)

        en, zh = read('en'), read('zh_cn')
        self.assertEqual(en.keys(), zh.keys())
        for key in en:
            # LÖVE uses string.format. Ordering and conversion types must match.
            def signature(value):
                return re.findall(r"%[-+ #0]*\d*(?:\.\d+)?([cdiouxXeEfgGqs])", value.replace('%%', ''))
            self.assertEqual(signature(key), signature(en[key]), key)
            self.assertEqual(signature(en[key]), signature(zh[key]), key)


if __name__ == '__main__':
    unittest.main()
