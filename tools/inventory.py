"""Inventory the clean, hash-locked CI environment before running audit tools."""
import json
from importlib import metadata
from pathlib import Path
import re


def inventory():
    rows = []
    for package in metadata.distributions():
        data = package.metadata
        name = re.sub(r"[-_.]+", "-",data["Name"]).lower()
        if name in {"pip","setuptools","wheel"}:
            continue
        expression = data.get("License-Expression") or data.get("License","")
        classifiers = [c for c in data.get_all("Classifier",[]) if c.startswith("License ::")]
        if not expression and not classifiers:
            raise SystemExit("Missing licence evidence for " + name)
        rows.append({"name":name,"version":package.version,
                     "license":expression,"classifiers":classifiers,
                     "files":data.get_all("License-File",[])})
    return sorted(rows,key=lambda r:r["name"])


if __name__ == "__main__":
    out = Path("evidence")
    out.mkdir(exist_ok=True)
    rows = inventory()
    if not {"fastapi","uvicorn","numpy","scipy","httpx"} <= {r["name"] for r in rows}:
        raise SystemExit("Incomplete inventory")
    (out/"licences.json").write_text(json.dumps(rows,indent=2))
    (out/"audit-input.txt").write_text("".join(f"{r['name']}=={r['version']}\n" for r in rows))
    for row in rows:
        print(row["name"],row["version"],row["license"].splitlines()[:1] or row["classifiers"])
