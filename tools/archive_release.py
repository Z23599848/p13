"""Build and verify a deterministic, read-only archive-viewer distribution.

The package contains only allowlisted static assets and documentation.
Verification checks structure and integrity, not authenticity or flight fitness.
No extraction, arbitrary path inclusion, runtime dependency or network access.
"""
import argparse
import hashlib
import io
import json
import os
from pathlib import Path
import re
import stat
import tempfile
import zipfile

ROOT = Path(__file__).resolve().parents[1]
SCHEMA = "p13.archive-release.v1"
MAX_ENTRY = 256 * 1024
MAX_PACKAGE = 1024 * 1024
SOURCE_MAP = {"index.html": "web/replay.html",
              "replay.css": "web/replay.css",
              "replay.js": "web/replay.js",
              "controller-logs.js": "web/controller-logs.js",
              "README.txt": "docs/archive-release.txt"}
MEMBERS = frozenset((*SOURCE_MAP, "manifest.json"))
REVISION = re.compile(r"[0-9a-f]{40}")
DIGEST = re.compile(r"[0-9a-f]{64}")


class ReleaseError(ValueError):
    """A malformed or unverifiable release."""


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def canonical_json(value):
    return (json.dumps(value, sort_keys=True, separators=(",", ":"),
                       ensure_ascii=True) + "\n").encode("ascii")


def unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ReleaseError("Duplicate manifest key")
        result[key] = value
    return result


def build_bytes(root, revision):
    if not isinstance(revision, str) or not REVISION.fullmatch(revision):
        raise ReleaseError("Expected a full lowercase Git commit SHA")
    payload = {}
    for name, relative in SOURCE_MAP.items():
        source = root / relative
        if source.is_symlink() or not source.is_file():
            raise ReleaseError("Missing or invalid source asset: " + relative)
        if source.stat().st_size > MAX_ENTRY:
            raise ReleaseError("Source asset too large")
        data = source.read_bytes()
        if len(data) > MAX_ENTRY:
            raise ReleaseError("Source asset too large")
        if name == "index.html":
            # The portable edition never links to the separate live service.
            old = b'<a href="/">p13</a>'
            if data.count(old) != 1:
                raise ReleaseError("Unexpected archive navigation markup")
            data = data.replace(old, b'<strong>p13</strong>')
        payload[name] = data
    manifest = {"schema": SCHEMA, "source_revision": revision,
                "edition": "read-only-archive",
                "files": [{"path": name, "size": len(data), "sha256": sha256(data)}
                          for name, data in sorted(payload.items())]}
    payload["manifest.json"] = canonical_json(manifest)
    result = io.BytesIO()
    with zipfile.ZipFile(result, "w", compression=zipfile.ZIP_STORED) as package:
        for name, data in sorted(payload.items()):
            info = zipfile.ZipInfo(name, (1980, 1, 1, 0, 0, 0))
            info.create_system = 3
            info.external_attr = (stat.S_IFREG | 0o644) << 16
            info.compress_type = zipfile.ZIP_STORED
            package.writestr(info, data)
    data = result.getvalue()
    if len(data) > MAX_PACKAGE:
        raise ReleaseError("Package exceeds size limit")
    verify_bytes(data, revision)
    return data


def verify_bytes(data, expected_revision=None):
    if not isinstance(data, bytes) or len(data) > MAX_PACKAGE:
        raise ReleaseError("Package exceeds size limit")
    if expected_revision is not None and (
            not isinstance(expected_revision, str)
            or not REVISION.fullmatch(expected_revision)):
        raise ReleaseError("Invalid expected source revision")
    try:
        with zipfile.ZipFile(io.BytesIO(data)) as package:
            infos = package.infolist()
            if len(infos) != len(MEMBERS) or {i.filename for i in infos} != MEMBERS:
                raise ReleaseError("Unexpected or duplicate package members")
            if package.comment:
                raise ReleaseError("Unexpected archive comment")
            for info in infos:
                if (info.is_dir() or info.flag_bits & 1 or
                        info.compress_type != zipfile.ZIP_STORED or
                        info.file_size > MAX_ENTRY or
                        info.compress_size != info.file_size or
                        stat.S_IFMT(info.external_attr >> 16) != stat.S_IFREG):
                    raise ReleaseError("Unsupported package member")
            raw = package.read("manifest.json")
            manifest = json.loads(raw.decode("ascii"), object_pairs_hook=unique_object)
            if (not isinstance(manifest, dict) or set(manifest) !=
                    {"schema", "source_revision", "edition", "files"} or
                    manifest["schema"] != SCHEMA or
                    manifest["edition"] != "read-only-archive" or
                    not isinstance(manifest["source_revision"], str) or
                    not REVISION.fullmatch(manifest["source_revision"])):
                raise ReleaseError("Invalid manifest schema")
            if expected_revision is not None and manifest["source_revision"] != expected_revision:
                raise ReleaseError("Source revision mismatch")
            entries = manifest["files"]
            if not isinstance(entries, list) or len(entries) != len(SOURCE_MAP):
                raise ReleaseError("Invalid manifest inventory")
            names = set()
            for entry in entries:
                if (not isinstance(entry, dict) or
                        set(entry) != {"path", "size", "sha256"} or
                        not isinstance(entry["path"], str) or
                        entry["path"] not in SOURCE_MAP or entry["path"] in names or
                        type(entry["size"]) is not int or
                        not isinstance(entry["sha256"], str) or
                        not DIGEST.fullmatch(entry["sha256"])):
                    raise ReleaseError("Invalid manifest entry")
                name = entry["path"]
                names.add(name)
                asset = package.read(name)
                if len(asset) != entry["size"] or sha256(asset) != entry["sha256"]:
                    raise ReleaseError("Asset digest or size mismatch: " + name)
            if names != set(SOURCE_MAP) or raw != canonical_json(manifest):
                raise ReleaseError("Noncanonical or incomplete manifest")
            return {"schema": SCHEMA, "source_revision": manifest["source_revision"],
                    "files": len(entries), "package_sha256": sha256(data),
                    "verification": "integrity-only"}
    except (zipfile.BadZipFile, UnicodeError, json.JSONDecodeError,
            NotImplementedError, RuntimeError, RecursionError, OSError) as exc:
        raise ReleaseError("Invalid release archive") from exc


def write_atomic(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = None
    try:
        with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as handle:
            temp = Path(handle.name)
            handle.write(data)
        os.replace(temp, path)
    finally:
        if temp is not None:
            temp.unlink(missing_ok=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    build = sub.add_parser("build")
    build.add_argument("--revision", required=True)
    build.add_argument("--output", type=Path, required=True)
    verify = sub.add_parser("verify")
    verify.add_argument("package", type=Path)
    verify.add_argument("--revision")
    args = parser.parse_args(argv)
    try:
        if args.command == "build":
            data = build_bytes(ROOT, args.revision)
            report = verify_bytes(data, args.revision)
            write_atomic(args.output, data)
        else:
            if args.package.stat().st_size > MAX_PACKAGE:
                raise ReleaseError("Package exceeds size limit")
            with args.package.open("rb") as handle:
                report = verify_bytes(handle.read(MAX_PACKAGE + 1), args.revision)
        print(json.dumps(report, sort_keys=True))
        return 0
    except (OSError, ReleaseError) as exc:
        parser.exit(1, "Release verification failed: " + str(exc) + "\n")


if __name__ == "__main__":
    raise SystemExit(main())
