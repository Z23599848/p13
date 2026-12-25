"""Build a source-only local bundle. Never traverse the operator directory."""
import hashlib
from pathlib import Path
import sys
from zipfile import ZipFile, ZipInfo

ROOT = Path(__file__).resolve().parents[1]
FILES = (
    "docs/identity-and-security.md", "docs/workspace.md", "docs/operations.md", "SECURITY.md", "requirements-workspace.lock",
    "workspace/__init__.py", "workspace/__main__.py", "workspace/api.py",
    "workspace/limits.py", "workspace/store.py", "workspace/ui/index.html",
    "workspace/ui/workspace.css", "workspace/ui/workspace.js",
)


def build(target, root=ROOT):
    target = Path(target)
    target.parent.mkdir(parents=True, exist_ok=True)
    with ZipFile(target, "x") as bundle:
        for name in sorted(FILES):
            path = root / name
            if path.resolve() != root.resolve() / name or not path.is_file():
                raise ValueError("Invalid release input")
            info = ZipInfo(name)
            info.create_system = 3
            info.external_attr = 0o100644 << 16
            bundle.writestr(info, path.read_bytes().replace(b"\r\n", b"\n"))
    return hashlib.sha256(target.read_bytes()).hexdigest()


if __name__ == "__main__":
    print(build(sys.argv[1]), Path(sys.argv[1]).name)
