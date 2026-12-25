# Multi-tenant workspace â€” local administrative preview

The P13 workspace is a distinct metadata registry. It categorises mission
records without executing or scheduling them. It has no route, trajectory,
navigation, dispatch, cargo manifest, passenger booking, vehicle interface
or command channel, and imports neither the legacy flight model nor its
server. It makes no operational, transportation or airworthiness claim.

## Domain and tenancy

- Tenant: independent organisation.
- Member: one tenant, one role, one random bearer credential.
- Record: tenant-owned identifier, short title, category, draft/archived
  administrative state and creation time. No flight approval is implied.
- Audit: creation and archive actions recorded in the same transaction.
  Audit events are restricted to their tenant.

Categories: industrial, logistics, parcel_delivery, passenger_transport,
research, education, other. A title is only a display label. Do not enter
sensitive customer/passenger information or operational instructions.

| Capability | Viewer | Editor | Admin |
|---|---|---|---|
| Read own tenant records | Yes | Yes | Yes |
| Create own tenant draft | No | Yes | Yes |
| Archive own tenant record | No | No | Yes |
| Read own tenant audit | No | No | Yes |
| Access another tenant | No | No | No |

Local operators create organisations, provision members and revoke credentials
through the CLI, not through an exposed administrative API. Token hashes are
stored instead of plaintext. Credentials carry one tenant membership; the
server derives the tenant from authentication, not request data.

## Local setup

Use a trusted Linux checkout and Python 3.12 virtual environment. Install
with `python -m pip install --require-hashes -r requirements-workspace.lock`.
Use a native POSIX filesystem. Windows mode bits do not enforce this policy. Initialise a new private database directory owned by the
operator, with mode 0700:

    python -m workspace --db workspace-data/registry.sqlite init
    python -m workspace --db workspace-data/registry.sqlite tenant "Example organisation"

Use the returned tenant identifier in the next local operator command:

    python -m workspace --db workspace-data/registry.sqlite member TENANT_ID "Local editor" editor
    python -m workspace --db workspace-data/registry.sqlite serve

The member command displays a newly generated credential once. Do not share,
commit, log or paste it into an untrusted application. Revoke a member with:

    python -m workspace --db workspace-data/registry.sqlite revoke TENANT_ID MEMBER_ID

Visit http://127.0.0.1:8001/ and enter the local member credential.
Sign out before changing organisation. The UI keeps the credential in memory
and clears records, forms and pending responses on sign-out or navigation.
Use a private browser profile without password saving or extensions.
The dashboard lists 12 records per page. Select a title for details. Editors
can create drafts. Admins can archive, view activity and change display labels.
The record snapshot retains the label and version applied at creation.

Alternatively, use a trusted local API client with Authorization: Bearer TOKEN, avoiding
shell history and shared logs. The API listens only at 127.0.0.1:8001.
Cross-origin browser requests are not supported. The archive and live
experimental simulator remain separate.

## Local operator lifecycle

Run init to upgrade an existing local preview only after a verified backup.
See [recovery and release](operations.md). Unknown schema versions are rejected.
Use a dedicated operator account and synthetic identifiers only.

    python -m workspace --db workspace-data/registry.sqlite configure TENANT_ID name "Sample"
    python -m workspace --db workspace-data/registry.sqlite role TENANT_ID MEMBER_ID viewer
    python -m workspace --db workspace-data/registry.sqlite configure TENANT_ID state suspended
    python -m workspace --db workspace-data/registry.sqlite history TENANT_ID

Suspension denies every credential and prevents new enrolment. Setting state
to active re-enables previously valid memberships. Archive only from suspended
by setting state to archived. This revokes all memberships permanently and
retains audit history. There is no delete or restore command. History shows
the last 100 settings and membership changes for one organisation. Local CLI
actions are attributed to the single operator role. Template changes use the
authenticated member ID. Role changes are effective at the next request.
Revoke and reprovision instead of elevating a potentially compromised key.

## API contract

| Method | Path | Purpose |
|---|---|---|
| GET | /healthz and /readyz | Process and schema probes |
| GET | /v1/templates | Seven current category labels and versions |
| PUT | /v1/templates/{category} | Admin only, JSON label of 1–48 characters, at most 100 versions including default |
| GET | /v1/me | Authenticated membership |
| GET | /v1/records | Tenant records; limit 1-100, offset 0-100000 |
| GET | /v1/records/{id} | Own tenant record |
| POST | /v1/records | Create administrative draft; JSON title and category only |
| POST | /v1/records/{id}/archive | Archive own record (admin) |
| GET | /v1/audit | Last 100 own tenant events (admin) |

Request bodies for creation and labels are capped at 4096 bytes. Extra keys, duplicate
keys, unknown categories and malformed titles are rejected. Authentication
and scoped authorization are required for access. A record outside the
authenticated tenant returns 404. No physical action is performed.

## Verification and remaining gates

The local test suite covers two separate tenants, the three roles,
authentication, revocation, tenant spoofing, cross-tenant read/archive/audit
denial, persistence, pagination, duplicate fields, body bounds, origin and
host checks, atomic audit rollback, idempotent archive and credential hashing.
The SQLite schema has composite foreign keys for audit tenant consistency.
Shared-database isolation is enforced by application queries, not independent
database credentials or row-level-security policies.

The [identity and threat review](identity-and-security.md) describes the
preview limits and proposed enterprise controls. The [PostgreSQL lab](operations.md)
is separate from SQLite. No independent security approval, managed identity,
immutable audit, distributed quotas, production recovery or public hosting.
Do not use personal information or operational customer data.
