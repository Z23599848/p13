INSERT INTO registry.tenants VALUES
 ('aaaaaaaa-aaaa-aaaa-aaaa-aaaaaaaaaaaa','Synthetic A'),
 ('bbbbbbbb-bbbb-bbbb-bbbb-bbbbbbbbbbbb','Synthetic B');
INSERT INTO registry.members(tenant,id,role,credential_hash)
SELECT t.id,gen_random_uuid(),r,sha256(convert_to(t.label || r,'UTF8'))
FROM registry.tenants t CROSS JOIN unnest(ARRAY['admin','editor','viewer']) r;
INSERT INTO registry.records(tenant,title,category)
SELECT id,label,'research' FROM registry.tenants;
