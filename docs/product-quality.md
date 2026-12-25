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
| SW-05 | Bounded CSV, ULog and DataFlash parsing with upstream comparisons | tests/replay.test.cjs, tests/controller-logs.test.cjs, tools/check_controller_logs.py | CI |
| SW-06 | Bound the rendered archive to 50 rows, preserve order | pageFor tests | CI plus browser review |
| SW-07 | Keyboard and screen-reader access, responsive layout | Chrome/Firefox viewport, keyboard and axe tests | human screen-reader review pending |
| SW-08 | Dependencies, reproducible release and licence inventory | pinned CI actions, requirements, dependency inventory and reproducible archive artifacts | hash locks and CI inventory, CycloneDX and advisory checks; redistribution review pending |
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

The archive reads CSV, ULog and DataFlash into browser memory and renders a bounded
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

## Executable traceability and portable release

The machine-readable registry in requirements.json links thirteen automated
requirements to named Python and Node tests, explicitly records three
manual review gates and one blocked model gate. Run python -m
tools.traceability to check the references. This is not test execution,
coverage or evidence of certification. The CI matrix performs the tests
separately and retains the traceability report.

The standalone archive ZIP uses only allowlisted assets, sorted members,
fixed timestamps, stored (uncompressed) data and a canonical manifest.
The verifier rejects unsupported members, duplicate names, incorrect
file sizes and digests, missing files, malformed manifests and mismatched
revision identifiers. A modified archive and rewritten manifest can be
internally consistent: compare the complete archive SHA-256 against
trusted build evidence. No signature or attestation is claimed.

The CI archive-release job builds only after the test matrix succeeds,
compares two builds and stores the verified artifact and checksum.
The portable edition contains no legacy simulation or historical logs.

## Portable edition verification (2026-12-25 UTC)

The extended local suite passed 32 Python and 13 Node tests. The
traceability check validated all 10 declared requirement references and
retained two manual gates and one blocked model gate. Two archive builds
with identical inputs and the same fixture revision were byte-identical.
An isolated headless Chrome session opened the extracted index.html using
file:// directly, loaded and cleared synthetic data, confirmed no link to
the live service and checked the 390-pixel mobile viewport. These local
checks are not a signed release, independent security review or proof of
cross-browser conformance. CI will package the exact checked-out revision.

## Interface refinement

See [UI design and browser smoke evidence](ui-design.md) for the redesigned archive workspace and its interaction boundaries.

## Workspace isolation preview

See [workspace architecture and validation](workspace.md). Tenant isolation is tested at the application layer; independent review, production tenancy, identity management and deployment gates remain open. The portable archive package does not include the workspace service.

See [browser evidence and dependency scope](verification.md) for the two supported Python jobs, automated accessibility checks and pending manual review.
