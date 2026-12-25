-- One psql backend reused across requests, including aborted transactions.
SET search_path = registry, pg_catalog;
SET plpgsql.check_asserts = on;
DO $$ BEGIN
  ASSERT current_user='p13_app' AND NOT EXISTS (
    SELECT FROM pg_roles WHERE rolname=current_user AND (rolsuper OR rolbypassrls));
  ASSERT NOT pg_has_role(current_user,'p13_owner','MEMBER');
  ASSERT NOT has_table_privilege('registry.members','SELECT');
  ASSERT NOT has_table_privilege('registry.audit','INSERT');
  ASSERT NOT EXISTS (SELECT FROM records);
END $$;

BEGIN;
SET LOCAL p13.credential='Synthetic Aeditor';
DO $$ BEGIN
  ASSERT (SELECT count(*)=1 AND min(title)='Synthetic A' FROM records);
  BEGIN
    INSERT INTO records(tenant,title,category)
      VALUES ('bbbbbbbb-bbbb-bbbb-bbbb-bbbbbbbbbbbb','Wrong tenant','other');
    RAISE EXCEPTION 'tenant boundary failed';
  EXCEPTION WHEN insufficient_privilege THEN NULL;
  END;
  UPDATE records SET state='archived';
  ASSERT NOT FOUND;
  ASSERT NOT EXISTS (SELECT FROM audit);
END $$;
INSERT INTO records(tenant,title,category) SELECT org,'Added','industrial' FROM actor();
COMMIT;
DO $$ BEGIN ASSERT NOT EXISTS (SELECT FROM records); END $$;

BEGIN;
SET LOCAL p13.credential='Synthetic Badmin';
DO $$ BEGIN
  ASSERT (SELECT count(*)=1 AND min(title)='Synthetic B' FROM records);
  ASSERT NOT EXISTS (SELECT FROM audit);
  UPDATE records SET state='archived' WHERE title='Added';
  ASSERT NOT FOUND;
END $$;
ROLLBACK;
DO $$ BEGIN ASSERT NOT EXISTS (SELECT FROM records); END $$;
BEGIN;
SET LOCAL p13.credential='Synthetic Aadmin';
UPDATE records SET state='archived' WHERE title='Added';
DO $$ BEGIN
  ASSERT (SELECT count(*)=2 FROM audit);
  ASSERT (SELECT count(*)=1 FROM records WHERE state='archived');
END $$;
COMMIT;
BEGIN;
SET LOCAL p13.credential='Synthetic Aviewer';
DO $$ BEGIN
  ASSERT (SELECT count(*)=2 FROM records);
  ASSERT NOT EXISTS (SELECT FROM audit);
  BEGIN
    INSERT INTO records(tenant,title,category) SELECT org,'Viewer','other' FROM actor();
    RAISE EXCEPTION 'viewer wrote';
  EXCEPTION WHEN insufficient_privilege THEN NULL;
  END;
END $$;
COMMIT;
