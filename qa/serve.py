"""Disposable loopback fixtures for automated browser checks only."""
import json
import os
from pathlib import Path
import tempfile

import uvicorn
from workspace.api import create_app
from workspace.store import Store


if __name__ == "__main__":
    os.umask(0o077)
    with tempfile.TemporaryDirectory() as tmp:
        store = Store(Path(tmp) / "browser.sqlite")
        store.initialise()
        keys = {}
        for name, role in [("Alpha","admin"),("Beta","viewer")]:
            tenant = store.create_tenant(name)
            _,keys[name] = store.provision(tenant,"Sample",role)
        Path(os.environ["P13_FIXTURE"]).write_text(json.dumps(keys))
        uvicorn.run(create_app(store),host="127.0.0.1",port=8001,access_log=False)
