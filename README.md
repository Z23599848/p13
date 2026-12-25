# p13 — Orbital Stick Mission Planner

An experimental rocket-flight simulator with a browser-based 3D globe, live telemetry and CSV flight logs.

The project extends a falling-stick simulation into a simplified Earth-scale launch, payload-deployment and landing scenario. It is an educational prototype for exploring physics, guidance and visualisation; it has not been validated for aerospace engineering or real flight operations.

![Mission setup controls beside the CesiumJS globe](docs/images/simulator.png)

*The application in its initial standby state, before ignition.*

## What it does

- Simulates motion and attitude in Earth-centred Cartesian coordinates using NumPy and SciPy.
- Progresses through ascent, coast, payload deployment, descent and landing phases.
- Streams telemetry from a FastAPI backend to the browser over a WebSocket, targeting 20 updates per second.
- Displays the vehicle and flight path on a **CesiumJS** globe.
- Writes separate vehicle-state and mission-telemetry CSV files to `logs/`, with unique per-run names.
- Provides a responsive dashboard, explicit start/stop controls, bounded telemetry history and CSV export.
- Validates mission messages and reports cancellation, errors, resource limits and terminal states separately.

## Run locally

Use Python 3 and run commands from the repository root. A virtual environment keeps the simulator's dependencies separate from other projects.

```bash
python -m venv .venv
```

Activate it on Windows:

```powershell
.venv\Scripts\Activate.ps1
```

Or on macOS / Linux:

```bash
source .venv/bin/activate
```

Install dependencies and start the application:

```bash
python -m pip install -r requirements.txt
python server.py
```

Open [localhost:8000](http://localhost:8000) to inspect the legacy dashboard. **Start simulation** currently reports the known model error. Use the read-only archive below for a working synthetic example. The interface displays the model phase and telemetry; **Stop** cancels the run. The CSV export contains up to 6,000 displayed samples.

The browser loads CesiumJS and globe imagery from external services. The dashboard styling is local; if the globe cannot initialise, numerical telemetry and CSV export remain available. The screenshot above depicts the earlier interface.

## Read-only telemetry archive

Open [the archive](http://localhost:8000/static/replay.html) from the local
service, or open web/replay.html from a local checkout in a browser that permits
local sibling assets. Use Synthetic demo without a live simulation, or import
an existing dashboard export (not the full diagnostic log format). Files are
processed in browser memory, with a 1 MiB and 6,000-record limit, strict numeric
and phase parsing, and 50-row pages. No uploads, external libraries, mapping,
or control commands. Loaded values are not validated physical measurements.
See [product quality gates](docs/product-quality.md) for the remaining gaps.

The redesigned data laboratory adds workspace navigation, import-status cards,
record inspection, direct sample selection, compact rows and light/dark themes.
See [interface design and validation](docs/ui-design.md).

## Multi-tenant administrative workspace (preview)

A separate local dashboard, API and SQLite registry allow independent organisations
to manage administrative mission records for industrial, logistics, parcel
delivery, passenger transport, research, education and other categories.
Role-scoped credentials enforce tenant isolation, record access and audit
permissions. No default account or credential is created.

This is an administrative metadata service, not a flight controller, delivery
dispatcher, passenger booking system or operational planning service. It has
no connection to the legacy model, archive viewer or vehicle hardware.
Start with [local setup and limitations](docs/workspace.md). The dashboard
is served at http://127.0.0.1:8001/ after local provisioning. Review the
[delivery roadmap](docs/delivery.md), [identity and threat model](docs/identity-and-security.md)
and [synthetic database recovery lab](docs/operations.md) before changing scope.

## Portable archive release

The archive has a separate, dependency-free distribution that excludes the
legacy model, server, historical logs and all non-allowlisted files. Build and
verify from a trusted clean checkout (Python 3.10+):

```sh
python -m tools.archive_release build --revision "$(git rev-parse HEAD)" --output dist/p13-archive.zip
python -m tools.archive_release verify dist/p13-archive.zip --revision "$(git rev-parse HEAD)"
```

The revision argument records a caller-supplied identifier; it is not a
signature. CI builds from its checked-out revision, checks byte-for-byte
reproducibility and publishes the package, verification report and SHA-256
checksum only after the test matrix succeeds. Compare the checksum with a
trusted CI artifact before extracting to a new directory. This is an
educational read-only distribution, not an operational vehicle system.

## Project structure

| Path | Purpose |
| --- | --- |
| [`physics.py`](physics.py) | Simulation state, coordinate conversion, forces, attitude and mission guidance |
| [`server.py`](server.py) | Bounded local FastAPI service, cancellation and WebSocket telemetry |
| [`mission.py`](mission.py) | Strict input validation |
| [`tests/`](tests/) | Python and JavaScript regression tests |
| [`web/`](web/) | Browser interface and CesiumJS visualisation |
| [`logs/`](logs/) | CSV flight-state and diagnostic telemetry output |
| [`falling_stick.py`](falling_stick.py) | Earlier standalone falling-stick simulator |

## Model and limitations

**Known model blocker:** the legacy initial orientation frame is invalid. Current
SciPy versions reject it; older versions could silently convert it. The service
now rejects the invalid frame consistently before starting a simulation, reports
an explicit error, and releases its resources. Live simulation remains blocked
until the underlying experimental model has been independently validated.
The software regression tests use synthetic display data where appropriate and
also verify the real model rejection. Passing CI is not evidence of a functioning
or physically accurate flight model.


The model uses a spherical Earth, hard-coded vehicle constants and simplified guidance and environmental assumptions. Mission outcomes depend on the selected inputs; the interface does not guarantee a successful deployment or landing.

The backend advances the model in 0.05-second steps and currently performs two simulation steps per telemetry update. This makes simulated time advance faster than wall-clock time.

The server is a local development prototype. There is no published numerical validation or benchmark suite establishing physical accuracy. The legacy physics engine uses the phase label LANDED for terminal ground contact as well as its nominal landing condition; it is not evidence of a successful landing. This release deliberately does not alter the guidance or force model.

## Reliability and testing

The default server binds to 127.0.0.1:8000. It accepts one mission per WebSocket connection, limits concurrent missions to two per process and limits each run to 12,000 simulation steps (600 simulated seconds). Initial configuration has a 30-second timeout. Browser origins are restricted to the documented localhost URLs; this is not an authentication mechanism or a public deployment design. New CSV logs are ignored by Git; previously tracked historical logs are unchanged. Periodically archive or remove old local logs to manage disk use.

Run the regression checks with Python 3.10+ and Node.js 18+:

```sh
python -m pip install -r requirements-dev.txt
python -m tools.traceability
python -m unittest discover -s tests -v
node --check web/app.js
node --check web/replay.js
node --test tests/*.test.cjs
```

GitHub Actions runs the checks on Python 3.10 and 3.12. These checks establish transport, validation, logging and UI data-contract behaviour, not aerospace accuracy. See [the WebSocket contract](docs/protocol.md) for message formats.
