# Product engineering quality gates

Scope: local educational software and read-only recorded-data display.
No operational aerospace certification or flight-control capability is claimed.
This document is a proposed release checklist, not evidence of conformity
with any external standard.

| ID | Requirement | Verification | Current gate |
|---|---|---|---|
| SW-01 | Strict mission-message validation and bounded connections | tests/test_mission.py, tests/test_server.py | CI |
| SW-02 | Reject the known invalid experimental orientation, release handles | real-model rejection tests | CI |
| SW-03 | Separate service health from model validation | test_read_only_archive_and_security_headers | CI |
| SW-04 | Local read-only archive, no uploads or command channel | replay.html CSP, replay.js inspection, server header test | CI plus browser review |
| SW-05 | Strict bounded CSV parsing, malformed input rejected | tests/replay.test.cjs | CI |
| SW-06 | Bound the rendered archive to 50 rows, preserve order | pageFor tests | CI plus browser review |
| SW-07 | Keyboard and screen-reader access, responsive layout | semantic controls and manual checks | manual verification pending |
| SW-08 | Dependencies, reproducible release and licence inventory | pinned CI actions, requirements, pip freeze and machine-readable pip list artifacts | CI inventory; lockfiles, formal SBOM and licence audit pending |
| SW-09 | Deployment security and operations | SECURITY.md and threat review | external deployment not approved |
| MODEL-01 | Independent physical model validation | specialist validation evidence | blocked; no operational use |

## Release process

1. Review the exact source commit and scope of changes.
2. Install in a clean virtual environment; run pip check, Python tests,
   JavaScript syntax checks and Node tests on the supported CI matrix.
3. Record CI run IDs, dependency inventory and actual test outcomes.
4. Manually check the archive on desktop/mobile, keyboard and assistive
   technology; test import of an actual dashboard export and an invalid file.
5. Obtain independent review of security, dependency licences and release
   packaging. Do not treat the checklist as proof that reviews occurred.
6. Preserve known defects and document release limitations. Do not classify
   a model-rejection regression as successful simulated flight.

## Architecture boundary

The archive reads local CSV text into browser memory and renders a bounded
table. It intentionally has no socket, network request, map, navigation,
control algorithm or external SDK. The live legacy model and its WebSocket
service are separate. No archive data is transmitted to them.

## Recorded local evidence (2026-12-25 UTC)

A clean Python 3.10 virtual environment (NumPy 2.2.6, SciPy 1.15.3)
passed the 16 Python tests and dependency check. Node 18 passed 13 tests
and both browser-script syntax checks. An isolated headless Chrome profile
against a temporary loopback service verified demo loading, clearing,
valid local CSV import, malformed-file rejection, CSP blocking fetch,
and no horizontal document overflow at a 390-pixel viewport.
This was a smoke check, not full cross-browser, accessibility, or security
certification. The service and isolated browser were stopped after the test.
