# Verification record

## P13-017 · Dependency scope and licence review

The Python matrix installs requirements-ci.lock with mandatory hashes. The
workspace ZIP has a narrower install set in requirements-workspace.lock.
Refresh the CI lock from requirements-dev.txt using uv pip compile with
--universal --python-version 3.10 --generate-hashes --no-header --no-annotate.
For the workspace keep FastAPI and Uvicorn and their dependency closure
from the same resolution. Verify the isolated package with pip check and
the loopback smoke job. Regenerate qa/package-lock.json in qa with npm,
review changes and repeat the audit. Do not edit individual hashes.

Evidence for [Python 3.10](https://github.com/Z23599848/p13/actions/runs/51714035327/job/159864687370)
and [Python 3.12](https://github.com/Z23599848/p13/actions/runs/51714035327/job/159864687819)
at 19c7484 includes resolved Python packages and declared licence metadata.
Those jobs passed. That revision still had an unrelated browser failure.
Each matrix job publishes licences.json, an audit input, a CycloneDX JSON
SBOM and traceability results. The audit runs in a separate environment.
The SBOM covers installed Python project dependencies, including test packages.
It excludes pip, setuptools, wheel, host tools, CI actions, the external legacy
globe assets and npm browser tooling. The latter has its own lock and npm
audit. Results depend on available advisories at run time.

| Reviewed metadata | Packaging decision |
|---|---|
| FastAPI, Pydantic, AnyIO, h11, annotated and typing helpers, exceptiongroup | MIT declarations. Keep upstream licence texts with any redistributed copies. |
| Uvicorn, Starlette, Click, idna, HTTPX, httpcore, websockets | BSD-3-Clause declarations. Preserve notices and review attribution on redistribution. |
| typing-extensions and opentelemetry-api | PSF-2.0 and Apache-2.0. Check upstream notices before bundling. |
| NumPy and SciPy | Version-specific composite or long-form notices, including bundled native libraries. Excluded from the administrative runtime. Review exact wheels separately before redistribution. |
| certifi and axe-core | MPL-2.0, used outside the administrative bundle. No modified vendor sources in this change. |
| Playwright packages | Apache-2.0 test tooling only. Browser binaries are installed in CI and excluded from artifacts. |

The source ZIP contains no third-party packages. This engineering inventory
does not grant redistribution rights or establish upstream code integration.
Reassess the exact files and seek independent clearance before public release.

## P13-018 · Browser evidence

The [first run](https://github.com/Z23599848/p13/actions/runs/51713639960)
caught a Firefox submission failure and a light-theme contrast regression.
The [second run](https://github.com/Z23599848/p13/actions/runs/51714035327)
confirmed the Firefox fix and identified a temporary dark background after
a theme switch. Updating foreground and background together resolved the
contrast failure. The [next browser job](https://github.com/Z23599848/p13/actions/runs/51714482029/job/159866112751)
passed all eight cases in Chrome and Firefox at 390 and 1280 CSS pixels.
These are viewport tests, not physical mobile-device checks.

To reproduce on a disposable Linux account with Chrome, Node 22 and the
CI Python environment installed, start in qa with port 8001 free.

    npm ci --ignore-scripts
    npx --no-install playwright install firefox
    export P13_FIXTURE="$(mktemp)"
    trap 'rm -f "$P13_FIXTURE"' EXIT
    npx --no-install playwright test

The fixture creates unrelated synthetic organisations, writes ephemeral
access keys with restricted permissions and never uploads the key file.
Do not enable browser traces or capture authorization headers.

The extended suite also exercises organisation totals, filtering, archive
confirmation, cancellation by Escape, warning before idle sign-out and
session extension on both viewports. It advances a test clock to check
timeouts without a real 15-minute delay.

Manual gate still open. A reviewer should use a screen reader and keyboard
to check the skip link, sign-in failure and recovery, initial list focus,
title and state announcements, record details, audit changes, sign-out
and the absence of previous organisation data. Repeat archive import,
theme change, sample navigation, invalid file and clear. Record browser,
assistive technology version, revision, expected and observed behaviour.
File any failures with sanitised reproduction steps. Automated checks do
not establish WCAG conformance.
