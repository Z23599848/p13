# P13 local release and recovery

## P13-011 and P13-016 · Synthetic database lab

Run `bash lab/rehearse.sh` as an unprivileged Linux user with PostgreSQL 16
client and server binaries on PATH. The script creates a new cluster under
a mode-0700 temporary directory, listens only on its private Unix socket,
uses synthetic fixture credentials and removes the directory on exit.
Never point these fixtures at a shared database. The SQLite application
does not connect to this cluster.

The owner installs schema v1, seeds two organisations, then upgrades under a
transaction lock to v2. Unknown versions fail closed. The runtime role has
no ownership, membership-table access or row security bypass. Row policies
resolve a transaction-local credential against private membership hashes.
Never trust a caller-supplied tenant identifier. The test reuses one backend
after commit and rollback and exercises missing context, cross-tenant writes,
role restrictions, revocation and an audit constraint failure. A real pool
must begin a fresh transaction, bind a secret as a parameter with local scope,
roll back on exceptions and discard any session-level changes before reuse.
Review SQL logging, connection reset and secret handling before integration.

On 2026-12-25 [the PostgreSQL 16.16 rehearsal](https://github.com/Z23599848/p13/actions/runs/51712884767/job/159860973499)
passed at b1aaffc. The script repeated the migration, restored a custom-format
dump into an empty database, compared every sorted row in all five tables,
checked default denial, restored v1 separately and reran the v2 isolation
checks. Only use the run's postgres-lab job as evidence.
The lab measures functional recovery, with no production RTO or RPO claim.

Proposed retention pending owner review: nightly encrypted snapshots for
seven days, four weekly copies in separate storage and automatic expiry.
Use provider-managed envelope encryption with a separate key administrator,
restricted backup/restore roles, logged reads and periodic key rotation.
Rehearse a quarterly clean-host restore, including roles and keys, verify
data equivalence and negative access tests, and record elapsed time and
data loss before any cutover. The ephemeral test has no persistent backups.

## P13-020 · Administrative package

On Linux with Python 3.12, use a new directory and a private local filesystem.
Build with `python -m tools.workspace_release dist/workspace.zip`. Check
the downloaded ZIP against the matching CI checksum with
`sha256sum -c workspace.sha256`. The checksum is not a signature.
Extract into a new directory, create a virtual environment and install with
`python -m pip install --require-hashes -r requirements-workspace.lock`.
Follow [workspace setup](workspace.md). Do not expose port 8001. The ZIP
contains source and a lock, requires package installation and excludes all
databases, credentials, simulator code and vehicle logs.

GET /healthz reports process liveness. GET /readyz checks schema version
and table availability. Neither reports model status or tenant counts.
The single worker has a 32-connection limit, five-second keepalive,
five-second JSON read timeout, 4096-byte JSON limit and bounded lists.
Storage errors return a generic 503, slow submissions 408 and quota excess
429 with Retry-After. Access logging is off. Keep debug logs off. Monitor
status codes and latency locally without recording headers, bodies, URLs,
credentials or organisation identifiers. Stop on repeated readiness failures.

For an existing private preview, stop writes and the process. Make a
consistent SQLite backup using the sqlite3 backup API in a private directory.
Verify its integrity and test the upgrade on a copy before running init.
For rollback stop the service, preserve the failed copy, restore the backup
to a fresh directory with the matching previous package, check readiness
and scoped reads before resuming. Do not run old binaries against upgraded
data. Reconcile any writes since backup and reapply revocations before access.
Never overwrite an active database or mix WAL files across versions.
