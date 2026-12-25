import io
import json
import stat
import unittest
import warnings
import zipfile
from pathlib import Path
from tools.archive_release import (
    MAX_PACKAGE, ROOT, SOURCE_MAP, ReleaseError, build_bytes,
    canonical_json, sha256, verify_bytes,
)

REVISION = "a" * 40


def repack(data, transform):
    with zipfile.ZipFile(io.BytesIO(data)) as original:
        entries = [(info.filename, original.read(info)) for info in original.infolist()]
    out = io.BytesIO()
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", UserWarning)
        with zipfile.ZipFile(out, "w") as package:
            for name, content in transform(entries):
                info = zipfile.ZipInfo(name)
                info.create_system = 3
                info.external_attr = (stat.S_IFREG | 0o644) << 16
                package.writestr(info, content)
    return out.getvalue()


class ReleaseTests(unittest.TestCase):
    def setUp(self):
        self.data = build_bytes(ROOT, REVISION)

    def test_deterministic_build_and_inventory(self):
        self.assertEqual(self.data, build_bytes(ROOT, REVISION))
        report = verify_bytes(self.data, REVISION)
        self.assertEqual(report["files"], len(SOURCE_MAP))
        self.assertEqual(report["package_sha256"], sha256(self.data))
        self.assertEqual(report["verification"], "integrity-only")
        with zipfile.ZipFile(io.BytesIO(self.data)) as z:
            self.assertEqual(set(z.namelist()), {*SOURCE_MAP, "manifest.json"})
            html = z.read("index.html")
            self.assertNotIn(b'<a href="/">', html)
            self.assertIn(b"connect-src 'none'", html)
            self.assertIn(b'synthetic demo', html.lower())

    def test_invalid_revision(self):
        for value in ("main", "A" * 40, "x" * 40, "", None):
            with self.subTest(value=value), self.assertRaises(ReleaseError):
                build_bytes(ROOT, value)
        with self.assertRaisesRegex(ReleaseError, "revision mismatch"):
            verify_bytes(self.data, "b" * 40)

    def test_asset_tamper(self):
        tampered = repack(self.data, lambda entries: [
            (name, data + b"!" if name == "replay.js" else data)
            for name, data in entries])
        with self.assertRaisesRegex(ReleaseError, "digest or size mismatch"):
            verify_bytes(tampered)

    def test_unknown_and_duplicate_members(self):
        for name in ("../escape", "replay.js", "logs/private.csv", "physics.py"):
            with self.subTest(name=name), self.assertRaises(ReleaseError):
                verify_bytes(repack(self.data, lambda entries: entries + [(name, b"x")]))

    def test_missing_member(self):
        with self.assertRaises(ReleaseError):
            verify_bytes(repack(self.data, lambda entries: [
                e for e in entries if e[0] != "replay.css"]))

    def test_malformed_or_duplicate_manifest_fields(self):
        for replacement in (b"[]", b'{"schema":1,"schema":2}', b"{"):
            with self.subTest(replacement=replacement), self.assertRaises(ReleaseError):
                verify_bytes(repack(self.data, lambda entries: [
                    (n, replacement if n == "manifest.json" else d) for n, d in entries]))

    def test_noncanonical_manifest(self):
        with self.assertRaisesRegex(ReleaseError, "Noncanonical"):
            verify_bytes(repack(self.data, lambda entries: [
                (n, json.dumps(json.loads(d), indent=2).encode()
                 if n == "manifest.json" else d) for n, d in entries]))

    def test_manifest_does_not_authenticate(self):
        # A rewritten manifest can describe changed bytes. The verifier makes
        # no signature or provenance guarantee; callers need a trusted digest.
        def change(entries):
            files = dict(entries)
            files["replay.js"] += b"\n// modified"
            manifest = json.loads(files["manifest.json"])
            for e in manifest["files"]:
                if e["path"] == "replay.js":
                    e.update(size=len(files["replay.js"]), sha256=sha256(files["replay.js"]))
            files["manifest.json"] = canonical_json(manifest)
            return list(files.items())
        changed = repack(self.data, change)
        self.assertNotEqual(verify_bytes(changed)["package_sha256"], sha256(self.data))

    def test_size_and_corruption(self):
        for bad in (b"", b"not a zip", self.data[:100], b"x" * (MAX_PACKAGE + 1)):
            with self.assertRaises(ReleaseError):
                verify_bytes(bad)
