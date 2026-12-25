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

Independent security review, dependency lockfiles, SBOM, licence review and
production deployment validation are outstanding. The legacy physical model
is not validated and is blocked by an invalid orientation frame.
