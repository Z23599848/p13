# Multi-tenant workspace — local administrative preview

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

Use a trusted checkout and Python virtual environment. Install the existing
requirements. Initialise a new private database directory owned by the
operator, with mode 0700:

    python -m workspace --db workspace-data/registry.sqlite init
    python -m workspace --db workspace-data/registry.sqlite tenant "Example organisation"

Use the returned tenant identifier in the next local operator command:

    python -m workspace --db workspace-data/registry.sqlite member TENANT_ID "Local editor" editor
    python -m workspace --db workspace-data/registry.sqlite serve

The member command displays a newly generated credential once. Do not share,
commit, log or paste it into an untrusted application. Revoke a member with:

    python -m workspace --db workspace-data/registry.sqlite revoke TENANT_ID MEMBER_ID

Use a trusted local API client with Authorization: Bearer TOKEN, avoiding
shell history and shared logs. The API listens only at 127.0.0.1:8001.
Cross-origin browser requests are not supported. The archive and live
experimental simulator remain separate; tenant UI is not implemented.

## API contract

| Method | Path | Purpose |
|---|---|---|
| GET | /v1/me | Authenticated membership |
| GET | /v1/records | Tenant records; limit 1-100, offset 0-100000 |
| GET | /v1/records/{id} | Own tenant record |
| POST | /v1/records | Create administrative draft; JSON title and category only |
| POST | /v1/records/{id}/archive | Archive own record (admin) |
| GET | /v1/audit | Last 100 own tenant events (admin) |

Request bodies for creation are capped at 4096 bytes. Extra keys, duplicate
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

Not production-ready: no independent penetration test, managed identity,
MFA, token expiry/rotation policy, tenant self-service, distributed rate
limits, tenant quotas, database RLS, backup/restore validation, immutable
audit log or operational retention policy. The recent audit endpoint is
bounded, not a complete audit-export service. Do not expose it publicly.
An actual human transport service would require specialist regulatory,
safety and independent assurance work beyond this software.
