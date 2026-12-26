CREATE TABLE tenants(id uuid PRIMARY KEY, label text NOT NULL);
CREATE TABLE members(
  tenant uuid REFERENCES tenants NOT NULL, id uuid NOT NULL,
  role text NOT NULL CHECK(role IN ('viewer','editor','admin')),
  credential_hash bytea UNIQUE NOT NULL CHECK(octet_length(credential_hash)=32),
  revoked boolean NOT NULL DEFAULT false,
  PRIMARY KEY(tenant,id)
);
CREATE TABLE records(
  tenant uuid REFERENCES tenants NOT NULL, id uuid DEFAULT gen_random_uuid(),
  title text NOT NULL CHECK(length(btrim(title)) BETWEEN 1 AND 120),
  category text NOT NULL CHECK(category IN ('industrial','logistics','parcel_delivery',
    'passenger_transport','research','education','other')),
  state text NOT NULL DEFAULT 'draft' CHECK(state IN ('draft','archived')),
  PRIMARY KEY(tenant,id)
);
CREATE TABLE audit(
  tenant uuid NOT NULL, record uuid NOT NULL, actor uuid NOT NULL,
  action text NOT NULL CHECK(action IN ('create','archive')),
  at timestamptz NOT NULL DEFAULT now(),
  FOREIGN KEY(tenant,record) REFERENCES records,
  FOREIGN KEY(tenant,actor) REFERENCES members,
  PRIMARY KEY(tenant,record,action)
);
