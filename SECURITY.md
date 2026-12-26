# Security

p13 is a local educational prototype, not an operational flight system.
Do not use it to operate or validate physical vehicles.

## Supported deployment

The development server listens on loopback. It is not designed for public
hosting, multi-user access or handling confidential data. Do not expose it
through a reverse proxy without an independent threat model, authentication,
authorisation, transport security, resource limits and security review.

The read-only archive processes local files in browser memory. It has a strict
content security policy, no network connections, bounded input size and a
fixed record schema. It is not a general CSV spreadsheet importer.
The legacy globe interface uses external assets and has different trust
boundaries. Neither interface is a hardened production sandbox.

## Reporting

Use GitHub's private vulnerability reporting if it is enabled, or request a
private maintainer contact channel. Do not post secrets, private data or
working exploit details in public issues. Include the affected commit,
reproduction conditions and observed impact.

## Known limitations

CI uses hash locks, a CycloneDX SBOM and package licence metadata. Independent
security, redistribution and production deployment approvals remain outstanding. The legacy physical model
is not validated and is blocked by an invalid orientation frame.

## Administrative workspace preview

The separate workspace API is loopback-only and intended for local development. Random per-member bearer credentials are stored as hashes; provisioning and revocation require local operator access. Record and audit queries are tenant-scoped. SQLite is shared at the application layer, not a database-level tenant isolation boundary. Do not store customer or passenger personal data, route plans or operational instructions. External deployment requires independent security review, TLS, enterprise identity, quotas, backup and retention controls. See [the threat model](docs/identity-and-security.md) and [local preview](docs/workspace.md).
