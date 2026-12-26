-- A tenant id or role supplied by the client is never an authority.
-- The private membership table is readable only by the owner.
CREATE FUNCTION registry.actor() RETURNS TABLE(org uuid, member uuid, capability text)
  LANGUAGE sql SECURITY DEFINER STABLE SET search_path = pg_catalog AS $$
  SELECT tenant,id,role FROM registry.members
  WHERE NOT revoked AND credential_hash = sha256(convert_to(
    nullif(current_setting('p13.credential',true),''), 'UTF8'))
$$;
REVOKE ALL ON FUNCTION registry.actor() FROM PUBLIC;
GRANT USAGE ON SCHEMA registry TO p13_app;
GRANT EXECUTE ON FUNCTION registry.actor() TO p13_app;

ALTER TABLE records ENABLE ROW LEVEL SECURITY;
ALTER TABLE records FORCE ROW LEVEL SECURITY;
CREATE POLICY own_read ON records FOR SELECT TO p13_app
  USING (tenant=(SELECT org FROM registry.actor()));
CREATE POLICY own_create ON records FOR INSERT TO p13_app
  WITH CHECK (state='draft' AND tenant=(SELECT org FROM registry.actor()
                                        WHERE capability IN ('editor','admin')));
CREATE POLICY own_archive ON records FOR UPDATE TO p13_app
  USING (state='draft' AND tenant=(SELECT org FROM registry.actor() WHERE capability='admin'))
  WITH CHECK (state='archived' AND tenant=(SELECT org FROM registry.actor() WHERE capability='admin'));
GRANT SELECT, INSERT(tenant,title,category), UPDATE(state) ON records TO p13_app;

ALTER TABLE audit ENABLE ROW LEVEL SECURITY;
ALTER TABLE audit FORCE ROW LEVEL SECURITY;
CREATE POLICY own_events ON audit FOR SELECT TO p13_app
  USING (tenant=(SELECT org FROM registry.actor() WHERE capability='admin'));
GRANT SELECT ON audit TO p13_app;
-- Only the owner-executed trigger may append an attributed event.
CREATE POLICY append_event ON audit FOR INSERT TO p13_owner
  WITH CHECK ((tenant,actor) IN (SELECT org,member FROM registry.actor()));
CREATE FUNCTION registry.log_change() RETURNS trigger
  LANGUAGE plpgsql SECURITY DEFINER SET search_path = pg_catalog AS $$
BEGIN
  INSERT INTO registry.audit(tenant,record,actor,action)
    VALUES(NEW.tenant, NEW.id, (SELECT member FROM registry.actor()),
           CASE WHEN TG_OP='INSERT' THEN 'create' ELSE 'archive' END);
  RETURN NEW;
END $$;
REVOKE ALL ON FUNCTION registry.log_change() FROM PUBLIC;
CREATE TRIGGER log_change AFTER INSERT OR UPDATE ON records
  FOR EACH ROW EXECUTE FUNCTION registry.log_change();
