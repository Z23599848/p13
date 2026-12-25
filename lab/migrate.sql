-- psql -X -v ON_ERROR_STOP=1. Run as the dedicated schema owner.
BEGIN;
SELECT pg_advisory_xact_lock(130016);
CREATE SCHEMA IF NOT EXISTS registry;
SET LOCAL search_path = registry, pg_catalog;
CREATE TABLE IF NOT EXISTS migrations(version integer PRIMARY KEY);
DO $$
BEGIN
  IF EXISTS (SELECT FROM migrations WHERE version NOT IN (1,2))
     OR (EXISTS (SELECT FROM migrations WHERE version=2)
         AND NOT EXISTS (SELECT FROM migrations WHERE version=1)) THEN
    RAISE EXCEPTION 'unsupported registry schema';
  END IF;
END $$;
SELECT NOT EXISTS (SELECT FROM migrations WHERE version=1) AS needs_base \gset
\if :needs_base
  \ir v1.sql
  INSERT INTO migrations VALUES (1);
\endif
\if :{?base_only}
  COMMIT;
  \quit
\endif
SELECT NOT EXISTS (SELECT FROM migrations WHERE version=2) AS needs_security \gset
\if :needs_security
  \ir v2.sql
  INSERT INTO migrations VALUES (2);
\endif
COMMIT;
