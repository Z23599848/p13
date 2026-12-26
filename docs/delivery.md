# Delivery decisions and review gates

## P13-021 · Roadmap

| Stage | Scope and acceptance evidence |
|---|---|
| Local baseline, P13-001–009 | [PR 1](https://github.com/Z23599848/p13/pull/1) integrated at d382da8. [Main checks](https://github.com/Z23599848/p13/actions/runs/51713161219) cover the local registry, archive and known model rejection. |
| Data and identity, P13-011/012/015/016 | Repeatable isolation and recovery lab, documented identity lifecycle, enforced local limits. Review before any real database change. |
| Administrative experience, P13-010/013/014 | Own-tenant dashboard, versioned display labels and lifecycle transitions with negative access tests. |
| Assurance, P13-017–020 | Locked installation, SBOM, licence and advisory evidence, repeatable browser tests, release ZIP and readiness. Human accessibility and independent security sign-off remain separate. |
| Policy, P13-022 | Review conceptual entitlements and synthetic cases below. |
| Hold, P13-023–025 | Independent model assessment, public deployment approval and real-world safety review remain blocked. |

### Decisions

- Keep the administrative service on a distinct loopback port with its own
  static assets and no simulator imports. This limits the credentials and
  external scripts visible to the dashboard.
- Keep SQLite for the single local operator. Evaluate PostgreSQL in a
  disposable lab to avoid migrating existing data before independent review.
- Store the template version and label on each draft. Renaming categories
  cannot rewrite history. Keep stable category keys for access and filtering.
- Generate inventories in CI for each supported environment. Verify archive
  and workspace artifacts separately. A checksum proves file consistency
  only when the comparator comes from a trusted build.

### Contribution procedure

1. Use an authenticated account with a verified address or its GitHub
   noreply address. Check the account and author before pushing. Attribute
   contributions accurately. Commit volume is not a review criterion.
2. Branch from the reviewed base. Reference the task ID and any issue URL
   in the PR, state the acceptance criteria, risks, negative cases, rollback
   and omitted work. Keep board-only notes private. Never add live data,
   tokens, databases, traces with credentials or external identity secrets.
3. Run Python discovery, Node tests and traceability as documented in the
   README. Use a clean hash-locked environment. For changes to identity,
   schema or access controls, require a second security reviewer before
   wider use. Obtain specialist review for model claims.
4. Compare the PR head SHA with the push run head SHA and check the PR
   merge candidate separately. Record links to the commit, runs and evidence
   on the corresponding tasks. On new commits repeat verification. Mark
   incomplete human checks as Review. Verified on branch requires passing
   acceptance checks. Mark Done only after merge and successful main checks.
5. Update statuses and blockers in the private project during the session.
   There is no background synchronisation. Keep unresolved external gates
   visible and avoid treating a green software build as release approval.

## P13-022 · Entitlement proposal only

An organisation owns a plan and effective dates. A member's role still
limits every action. Entitlements can narrow access, never elevate a role
or grant another tenant's resources. The proposed trial lasts 14 days from
explicit opt-in, uses synthetic records and a 100-draft storage allowance,
and ends read-only without automatic charges. Retain access to authorised
exports and deletion requests during a policy-defined grace period. Review
retention before any purge. A paid tier would need separately approved
terms and explicit consent. No payment collection, pricing or customer data.

Meter accepted creates once per tenant and idempotency key inside the
committing transaction. Archive does not reset usage. Keep service protection
limits independent of commercial limits. A future billing boundary would
receive opaque tenant IDs, period and aggregate usage only. Verify signed
notifications and deduplicate event IDs before changing entitlements.
Suspend access on administrative hold regardless of plan.

| Synthetic case | Expected decision |
|---|---|
| Trial viewer attempts first create | Deny by role, zero usage |
| Last allowed draft submitted twice | One accepted create and one usage unit |
| Two editors compete for final slot | One commits, one gets a scoped quota response |
| Trial expires at deadline | Existing authorised reads remain, writes stop |
| Another tenant reaches its cap | Independent allowance and no shared usage disclosure |
| Billing service unavailable or stale event arrives | No new grant, preserve last verified unexpired state |
| Admin suspends a paid organisation | Deny access until explicit reactivation |
