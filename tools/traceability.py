"""Validate declared test references without claiming coverage or test outcomes."""
import ast
import json
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[1]
ALLOWED_STATUS = {"automated", "manual_pending", "blocked"}
ID = re.compile(r"(?:SW|MODEL)-\d{2}")
PYTHON_TEST = re.compile(r"tests/test_[a-z0-9_]+\.py")
NODE_TEST = re.compile(r"tests/[a-z0-9_-]+\.test\.cjs")
NODE_DECLARATION = re.compile(r'(?m)^test\(\s*"([^"\n]+)"\s*,')


def referenced_tests(root, path):
    if not isinstance(path, str) or not (PYTHON_TEST.fullmatch(path) or NODE_TEST.fullmatch(path)):
        raise ValueError("Unsupported test path")
    source = root / path
    if source.is_symlink() or not source.is_file():
        raise ValueError("Missing test source: " + path)
    if source.stat().st_size > 256 * 1024:
        raise ValueError("Test source exceeds limit")
    text = source.read_text(encoding="utf-8")
    if path.endswith(".py"):
        names = [node.name for cls in ast.parse(text).body
                 if isinstance(cls, ast.ClassDef)
                 for node in cls.body if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef))
                 and node.name.startswith("test_")]
    else:
        names = NODE_DECLARATION.findall(text)
    if len(names) != len(set(names)):
        raise ValueError("Ambiguous test names in " + path)
    return set(names)


def validate(root, manifest):
    if (not isinstance(manifest, dict) or
            set(manifest) != {"schema", "scope", "requirements"} or
            manifest["schema"] != "p13.requirements.v1" or
            manifest["scope"] != "educational software and read-only archive"):
        raise ValueError("Invalid requirements schema")
    rows = manifest["requirements"]
    if not isinstance(rows, list) or not 1 <= len(rows) <= 100:
        raise ValueError("Invalid requirements list")
    seen = set()
    cache = {}
    counts = {status: 0 for status in sorted(ALLOWED_STATUS)}
    for row in rows:
        if (not isinstance(row, dict) or
                set(row) != {"id", "requirement", "status", "tests"} or
                not isinstance(row["id"], str) or not ID.fullmatch(row["id"]) or
                row["id"] in seen or not isinstance(row["requirement"], str) or
                not row["requirement"].strip() or
                not isinstance(row["status"], str) or row["status"] not in ALLOWED_STATUS or
                not isinstance(row["tests"], list) or len(row["tests"]) > 20):
            raise ValueError("Invalid or duplicate requirement")
        seen.add(row["id"])
        status = row["status"]
        if bool(row["tests"]) != (status == "automated"):
            raise ValueError("Automated requirements need test references; pending gates stay explicit")
        if row["id"].startswith("MODEL-") and status != "blocked":
            raise ValueError("Model gate cannot be cleared by software traceability")
        refs = set()
        for ref in row["tests"]:
            if (not isinstance(ref, dict) or set(ref) != {"path", "name"} or
                    not isinstance(ref["path"], str) or not isinstance(ref["name"], str)):
                raise ValueError("Invalid test reference")
            path, name = ref["path"], ref["name"]
            if path not in cache:
                cache[path] = referenced_tests(root, path)
            if name not in cache[path] or (path, name) in refs:
                raise ValueError("Missing or duplicate test: " + path + ":" + name)
            refs.add((path, name))
        counts[status] += 1
    if "MODEL-01" not in seen:
        raise ValueError("Missing explicit model gate")
    return {"schema": manifest["schema"], "requirements": len(rows),
            "counts": counts, "status": "references_valid",
            "limitation": "Test references only; not execution, coverage or certification."}


def main():
    try:
        path = ROOT / "docs/requirements.json"
        if path.stat().st_size > 128 * 1024:
            raise ValueError("Requirements file too large")
        report = validate(ROOT, json.loads(path.read_text(encoding="utf-8")))
        print(json.dumps(report, sort_keys=True))
        return 0
    except (OSError, ValueError, SyntaxError, RecursionError) as exc:
        print("Traceability failed: " + str(exc), file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
