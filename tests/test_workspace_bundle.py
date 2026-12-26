import tempfile
import unittest
from pathlib import Path
from zipfile import ZipFile

from tools.workspace_release import build, FILES


class BundleTests(unittest.TestCase):
    def test_deterministic_workspace_only(self):
        with tempfile.TemporaryDirectory() as directory:
            first, second = (Path(directory) / name for name in ("one.zip","two.zip"))
            self.assertEqual(build(first),build(second))
            self.assertEqual(first.read_bytes(),second.read_bytes())
            with ZipFile(first) as bundle:
                self.assertEqual(bundle.namelist(),sorted(FILES))
                self.assertIsNone(bundle.testzip())
                self.assertIn("workspace/ui/index.html",bundle.namelist())
                for name in bundle.namelist():
                    bundle.read(name).decode("utf-8")
                    self.assertFalse(name.startswith(("logs/","workspace-data/","web/","lab/")))
                    self.assertFalse(name.endswith((".sqlite",".csv","physics.py","server.py")))
