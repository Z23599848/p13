# Identity and security review plan

## P13-012 · Proposed enterprise identity

The current preview uses manually provisioned opaque credentials. The API enforces
an eight-hour default lifetime. Operators can rotate keys. The dashboard
clears idle sessions after 15 minutes. There is no MFA or provider login. Use disposable synthetic accounts only. The
following design is a prerequisite for shared use, not a deployed provider.

1. Keep OIDC configuration server-side. Pre-approve each issuer, client,
   exact HTTPS redirect URI, expected audiences and signing algorithms.
   Use authorization code with PKCE S256, single-use state and nonce bound
   to the initiating browser. Check signature, issuer, audience, authorised
   party, expiry, nonce and authentication time via a maintained library.
   Fail closed on unknown issuers, unavailable validation keys or consent
   errors. Rotate cached keys using trusted issuer metadata.
2. Identify users by issuer and subject. A verified email or a domain alone
   never grants membership. Require MFA at the IdP and verify the agreed
   assurance claim. Require fresh MFA within five minutes for invitations,
   role changes, credential rotation and archival.
3. A tenant administrator creates a one-use invitation bound to the tenant,
   intended identity and a least-privilege role. Store a digest and a 24-hour
   deadline. Verify the authenticated subject and consume it atomically.
   Audit issuance, acceptance, expiry and cancellation without identity tokens.
4. Use an opaque, rotated, HttpOnly, Secure, SameSite session cookie and CSRF
   protections. Keep provider tokens encrypted server-side. Limit inactivity
   to 15 minutes and total session lifetime to 8 hours. Rotate refresh tokens
   on each use and revoke the family on reuse. Never put secrets in URLs,
   browser storage, analytics, support exports or application logs.
5. Resolve active organisation, role and membership generation on each
   request. Switching organisations requires explicit selection, authorization,
   a fresh scoped session and cleared views. Role change or suspension
   increments the generation and invalidates existing sessions, invitations
   and caches. Offboarding revokes sessions, API credentials and delegated
   grants before acknowledging completion. Retry provider revocation with
   local access disabled. Protect the last administrator with a separately
   approved, audited recovery procedure.

Acceptance fixtures for future integration use two fake issuers and two
organisations. Reject wrong audience, nonce replay, missing MFA, expired
invitation, reused refresh token, a stale elevated session after demotion
and a revoked account during provider downtime. No real provider or users.

## P13-019 · Boundaries and evidence

| Boundary and risk | Control | Evidence or open action |
|---|---|---|
| Browser to loopback, forged origin or cached organisation | Exact host/origin, no cross-site requests, no-store, CSP, memory-only credential and sign-out reset | test_same_origin_assets_and_errors and qa/workspace.spec.js |
| Caller to organisation, forged identifiers | Derive tenant from active membership on every action, including writes | test_cross_tenant_read_and_write and test_input_bounds_and_tenant_spoofing |
| Viewer to writer or auditor | Viewer reads only, editor creates, admin archives and reads audit or changes labels | test_role_enforcement and test_template_snapshot_and_permissions |
| Operator to tenant lifecycle | Local privileged CLI, tenant/member match, suspension and terminal archival | test_lifecycle_and_operator_attribution. Replace shared operator label with verified named operators before shared use |
| Record to event consistency | Composite keys and atomic transactions, rollback on failure | test_audit_failure_rolls_back_record and lab/rehearse.sh |
| Pooled database session to next tenant | Separate non-owner app role, default deny, transaction-local credential, forced RLS on records and audit | lab/isolation.sql. Review a real pool implementation before adoption |
| Storage, backup and dependency trust | Private filesystem, digested tokens, synthetic recovery test, hash locks, evidence artifacts | Review host permissions, key custody, restore policy and dependency licences before distribution |
| Availability and logs | Request windows and caps, no raw exceptions in workspace responses, no access log | test_availability_and_redaction and test_concurrent_quota. Add gateway admission control before shared use |

A compromised local operator, compromised browser or arbitrary code execution
in the application is outside the isolation guarantee. SQLite trusts the
application process. The PostgreSQL lab protects rows, not the owner or a
stolen credential. The dashboard has no third-party scripts. A malicious
extension can observe credentials. Keep the model and archive separate.

**Independent review outstanding.** A separate reviewer must repeat the
matrix with disposable fixtures on the exact candidate revision, review
the code and deployment assumptions, record findings privately with
severity, owner and retest evidence, then explicitly accept residual risk.
Track the review under P13-019 and deployment under P13-024. No self-approval.

## P13-015 · Capacity policy

One loopback worker permits 60 authenticated requests per member and 180 per
tenant per fixed monotonic minute. Rejected requests do not debit the other
bucket. The response contains only a generic message and seconds to retry.
Client retries should wait at least that long and avoid replaying uncertain
writes. Template history stops at 100 versions per category. A 500-request
concurrency fixture validates admission under contention. Counters reset on
restart. Fixed windows allow boundary bursts. Unauthenticated traffic still
costs a credential lookup for a well-formed token.

For shared service, apply separate connection, byte and unauthenticated
request budgets at ingress. Use an atomic shared quota store with expiry,
per-tenant storage caps, per-member write limits and fair scheduling. Fail
closed on quota service loss and return generic 503 without occupancy data.
Measure only aggregate latency and rejection counts. Test burst boundaries,
worker restarts and noisy neighbours before scaling.
