"""Tenant-scoped administrative record storage with local provisioning."""
import hashlib
import re
import secrets
import sqlite3
import uuid
from contextlib import contextmanager
from pathlib import Path

CATEGORIES = frozenset({"industrial", "logistics", "parcel_delivery",
                        "passenger_transport", "research", "education", "other"})
ROLES = frozenset({"viewer", "editor", "admin"})
TOKEN = re.compile(r"[A-Za-z0-9_-]{43}")
SCHEMA = """
CREATE TABLE IF NOT EXISTS tenants (
 id TEXT PRIMARY KEY, name TEXT NOT NULL
);
CREATE TABLE IF NOT EXISTS members (
 id TEXT PRIMARY KEY, tenant_id TEXT NOT NULL REFERENCES tenants(id),
 name TEXT NOT NULL, role TEXT NOT NULL CHECK(role IN ('viewer','editor','admin')),
 token_hash TEXT UNIQUE NOT NULL, revoked INTEGER NOT NULL DEFAULT 0 CHECK(revoked IN (0,1)),
 UNIQUE(tenant_id,id)
);
CREATE TABLE IF NOT EXISTS records (
 tenant_id TEXT NOT NULL REFERENCES tenants(id), id TEXT NOT NULL,
 title TEXT NOT NULL, category TEXT NOT NULL CHECK(category IN
 ('industrial','logistics','parcel_delivery','passenger_transport','research','education','other')),
 state TEXT NOT NULL DEFAULT 'draft' CHECK(state IN ('draft','archived')),
 created_at TEXT NOT NULL DEFAULT CURRENT_TIMESTAMP,
 PRIMARY KEY(tenant_id,id)
);
CREATE TABLE IF NOT EXISTS audit (
 seq INTEGER PRIMARY KEY, tenant_id TEXT NOT NULL REFERENCES tenants(id),
 member_id TEXT NOT NULL, action TEXT NOT NULL CHECK(action IN ('create','archive')),
 record_id TEXT NOT NULL, recorded_at TEXT NOT NULL DEFAULT CURRENT_TIMESTAMP,
 FOREIGN KEY(tenant_id,member_id) REFERENCES members(tenant_id,id),
 FOREIGN KEY(tenant_id,record_id) REFERENCES records(tenant_id,id)
);
CREATE INDEX IF NOT EXISTS records_tenant ON records(tenant_id,created_at,id);
CREATE INDEX IF NOT EXISTS audit_tenant ON audit(tenant_id,seq);
"""


class Denied(Exception):
    pass


class Forbidden(Exception):
    pass


class Missing(Exception):
    pass


def text_field(value, maximum=120):
    if (not isinstance(value, str) or not 1 <= len(value.strip()) <= maximum
            or any(ord(c) < 32 or ord(c) == 127 for c in value)):
        raise ValueError("Invalid text field")
    return value.strip()


def digest(token):
    return hashlib.sha256(token.encode("ascii")).hexdigest()


class Store:
    def __init__(self, path):
        self.path = Path(path)

    @contextmanager
    def transaction(self, write=False):
        conn = sqlite3.connect(self.path, timeout=3, isolation_level=None)
        conn.row_factory = sqlite3.Row
        try:
            conn.execute("PRAGMA foreign_keys=ON")
            conn.execute("BEGIN IMMEDIATE" if write else "BEGIN")
            yield conn
            conn.commit()
        except BaseException:
            conn.rollback()
            raise
        finally:
            conn.close()

    def initialise(self):
        # Local operator must provide a dedicated private directory.
        self.path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        if self.path.parent.stat().st_mode & 0o077:
            raise ValueError("Workspace database directory must be private (0700)")
        if self.path.is_symlink():
            raise ValueError("Database must not be a symlink")
        fd = self.path.open("ab")
        fd.close()
        self.path.chmod(0o600)
        with self.transaction(write=True) as conn:
            conn.executescript("BEGIN IMMEDIATE;\n" + SCHEMA + "\nCOMMIT;")

    def create_tenant(self, name):
        tenant = uuid.uuid4().hex
        with self.transaction(write=True) as conn:
            conn.execute("INSERT INTO tenants VALUES (?,?)", (tenant, text_field(name)))
        return tenant

    def provision(self, tenant, name, role):
        if role not in ROLES:
            raise ValueError("Invalid role")
        member = uuid.uuid4().hex
        token = secrets.token_urlsafe(32)
        with self.transaction(write=True) as conn:
            if not conn.execute("SELECT 1 FROM tenants WHERE id=?", (tenant,)).fetchone():
                raise Missing()
            conn.execute("INSERT INTO members(id,tenant_id,name,role,token_hash) VALUES (?,?,?,?,?)",
                         (member,tenant,text_field(name),role,digest(token)))
        return member, token

    def revoke(self, tenant, member):
        with self.transaction(write=True) as conn:
            changed = conn.execute("UPDATE members SET revoked=1 WHERE tenant_id=? AND id=?",
                                   (tenant,member)).rowcount
            if not changed:
                raise Missing()

    @staticmethod
    def principal(conn, token, roles=ROLES):
        if not isinstance(token, str) or not TOKEN.fullmatch(token):
            raise Denied()
        member = conn.execute(
            "SELECT m.id,m.tenant_id,m.name,m.role,t.name AS tenant_name "
            "FROM members m JOIN tenants t ON m.tenant_id=t.id "
            "WHERE m.token_hash=? AND m.revoked=0", (digest(token),)).fetchone()
        if member is None:
            raise Denied()
        if member["role"] not in roles:
            raise Forbidden()
        return member

    def identity(self, token):
        with self.transaction() as conn:
            return dict(self.principal(conn, token))

    def list_records(self, token, limit=100, offset=0):
        if type(limit) is not int or not 1 <= limit <= 100 or type(offset) is not int or not 0 <= offset <= 100000:
            raise ValueError("Invalid page")
        with self.transaction() as conn:
            actor = self.principal(conn, token)
            return [dict(r) for r in conn.execute(
                "SELECT id,title,category,state,created_at FROM records WHERE tenant_id=? "
                "ORDER BY created_at DESC,id DESC LIMIT ? OFFSET ?",
                (actor["tenant_id"],limit,offset))]

    def get_record(self, token, record):
        with self.transaction() as conn:
            actor = self.principal(conn, token)
            row = conn.execute("SELECT id,title,category,state,created_at FROM records "
                               "WHERE tenant_id=? AND id=?", (actor["tenant_id"],record)).fetchone()
            if row is None:
                raise Missing()
            return dict(row)

    def create_record(self, token, title, category):
        title = text_field(title)
        if not isinstance(category, str) or category not in CATEGORIES:
            raise ValueError("Unknown category")
        record = uuid.uuid4().hex
        with self.transaction(write=True) as conn:
            actor = self.principal(conn,token,{"editor","admin"})
            tenant = actor["tenant_id"]
            conn.execute("INSERT INTO records(tenant_id,id,title,category) VALUES (?,?,?,?)",
                         (tenant,record,title,category))
            conn.execute("INSERT INTO audit(tenant_id,member_id,action,record_id) VALUES (?,?,?,?)",
                         (tenant,actor["id"],"create",record))
        return record

    def archive_record(self, token, record):
        with self.transaction(write=True) as conn:
            actor = self.principal(conn,token,{"admin"})
            tenant = actor["tenant_id"]
            row = conn.execute("SELECT state FROM records WHERE tenant_id=? AND id=?",
                               (tenant,record)).fetchone()
            if row is None:
                raise Missing()
            if row["state"] == "archived":
                return
            conn.execute("UPDATE records SET state='archived' WHERE tenant_id=? AND id=?",
                         (tenant,record))
            conn.execute("INSERT INTO audit(tenant_id,member_id,action,record_id) VALUES (?,?,?,?)",
                         (tenant,actor["id"],"archive",record))

    def audit(self, token):
        with self.transaction() as conn:
            actor = self.principal(conn,token,{"admin"})
            return [dict(row) for row in conn.execute(
                "SELECT member_id,action,record_id,recorded_at FROM audit "
                "WHERE tenant_id=? ORDER BY seq DESC LIMIT 100", (actor["tenant_id"],))]
