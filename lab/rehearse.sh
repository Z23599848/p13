#!/usr/bin/env bash
# Creates only an isolated, disposable cluster on a private Unix socket.
set -euo pipefail
cd "$(dirname "$0")"
umask 077
root=$(mktemp -d /tmp/p13-pg.XXXXXXXX)
export PGHOST="$root" PGPORT=55431 PGUSER=p13_lab PGDATABASE=postgres
unset PGSERVICE PGOPTIONS
trap 'pg_ctl -D "$root/data" -m fast -w stop >/dev/null || true; rm -rf -- "$root"' EXIT
initdb -D "$root/data" -U p13_lab -A trust --no-locale -E UTF8 >/dev/null
pg_ctl -D "$root/data" -l "$root/server.log" -o "-h '' -k $root -p $PGPORT" -w start
sql() { psql -Xq -v ON_ERROR_STOP=1 "$@"; }
sql -c 'CREATE ROLE p13_owner LOGIN; CREATE ROLE p13_app LOGIN NOSUPERUSER NOBYPASSRLS;'
createdb -O p13_owner sample
export PGDATABASE=sample
owner() { sql -U p13_owner "$@"; }
owner -v base_only=1 -f migrate.sql
owner -f fixtures.sql
pg_dump -Fc -f "$root/before"
owner -f migrate.sql
owner -f migrate.sql
sql -U p13_app -f isolation.sql
sql <<'SQL'
ALTER TABLE registry.audit ADD CONSTRAINT fail_test CHECK (false) NOT VALID;
SQL
sql -U p13_app <<'SQL'
BEGIN;
SET LOCAL p13.credential='Synthetic Aadmin';
DO $$ BEGIN
  BEGIN
    INSERT INTO registry.records(tenant,title,category)
      SELECT org,'Must roll back','other' FROM registry.actor();
    RAISE EXCEPTION 'missing audit failure';
  EXCEPTION WHEN check_violation THEN NULL;
  END;
  ASSERT (SELECT count(*)=2 FROM registry.records);
END $$;
COMMIT;
SQL
sql -c 'ALTER TABLE registry.audit DROP CONSTRAINT fail_test'
owner -c "UPDATE registry.members SET revoked=true WHERE role='viewer'"
sql -U p13_app -c "BEGIN; SET LOCAL p13.credential='Synthetic Aviewer'; DO \$\$ BEGIN ASSERT NOT EXISTS (SELECT FROM registry.records); END \$\$; COMMIT;"
pg_dump -Fc -f "$root/after"
# Unknown schema versions must halt without applying a migration.
owner -c 'INSERT INTO registry.migrations VALUES (999)'
if owner -f migrate.sql 2>"$root/reject"; then exit 1; fi
grep -q 'unsupported registry schema' "$root/reject"
owner -c 'DELETE FROM registry.migrations WHERE version=999'
snapshot() {
  for table in tenants members records audit migrations; do
    sql -d "$1" -Atc "SELECT row_to_json(r) FROM registry.$table r ORDER BY row_to_json(r)::text"
  done
}
createdb -O p13_owner restored
pg_restore -e -1 -d restored "$root/after"
snapshot sample > "$root/expected"
snapshot restored > "$root/actual"
cmp "$root/expected" "$root/actual"
sql -d restored -U p13_app -c 'DO $$ BEGIN ASSERT NOT EXISTS (SELECT FROM registry.records); END $$;'
createdb -O p13_owner rollback
pg_restore -e -1 -d rollback "$root/before"
sql -d rollback -c 'DO $$ BEGIN ASSERT (SELECT max(version)=1 FROM registry.migrations); ASSERT (SELECT count(*)=2 FROM registry.records); END $$;'
owner -d rollback -f migrate.sql
sql -d rollback -U p13_app -f isolation.sql
echo 'PASS: v1 -> v2 twice, tenant/role checks, failed audit, revocation, exact restore, v1 recovery and re-upgrade'
