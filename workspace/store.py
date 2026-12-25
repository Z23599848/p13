"""Tenant-scoped administrative record storage with local provisioning."""
import hashlib
import re
import secrets
import sqlite3
import time
import uuid
import unicodedata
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


VERSION = 3
DEFAULT_HOURS = 8
MIGRATION = """
ALTER TABLE tenants ADD COLUMN state TEXT NOT NULL DEFAULT 'active'
 CHECK(state IN ('active','suspended','archived'));
ALTER TABLE records ADD COLUMN template_version INTEGER NOT NULL DEFAULT 1;
ALTER TABLE records ADD COLUMN display_label TEXT NOT NULL DEFAULT '';
UPDATE records SET display_label=replace(category,'_',' ');
CREATE TABLE templates (
 tenant_id TEXT REFERENCES tenants(id) NOT NULL, category TEXT NOT NULL,
 version INTEGER NOT NULL CHECK(version BETWEEN 1 AND 100),
 label TEXT NOT NULL CHECK(length(label) BETWEEN 1 AND 48),
 PRIMARY KEY(tenant_id,category,version)
);
CREATE TABLE changes (
 seq INTEGER PRIMARY KEY, tenant_id TEXT NOT NULL REFERENCES tenants(id),
 actor TEXT NOT NULL, action TEXT NOT NULL, subject TEXT NOT NULL,
 recorded_at TEXT NOT NULL DEFAULT CURRENT_TIMESTAMP
);
CREATE INDEX changes_tenant ON changes(tenant_id,seq);
PRAGMA user_version=2;
"""
RECORD_FIELDS = "id,title,category,state,created_at,template_version,display_label"


class Denied(Exception):
    pass


class Forbidden(Exception):
    pass


class Missing(Exception):
    pass


def text_field(value, maximum=120):
    if (not isinstance(value, str) or not 1 <= len(value.strip()) <= maximum
            or any(unicodedata.category(c) in {'Cc', 'Cf', 'Cs'} for c in value)):
        raise ValueError("Invalid text field")
    return value.strip()


def digest(token):
    return hashlib.sha256(token.encode("ascii")).hexdigest()


class Store:
    def __init__(self, path, clock=time.time):
        self.clock = clock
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
            version = conn.execute("PRAGMA user_version").fetchone()[0]
            if version not in (0, 2, VERSION):
                raise ValueError("Unsupported workspace version")
            if version == 0:
                # executescript implicitly commits. Keep the version check,
                # data backfill and schema changes in one write transaction.
                for sql in (SCHEMA + MIGRATION).split(";"):
                    if sql.strip():
                        conn.execute(sql)
            if version < 3:
                conn.execute("ALTER TABLE members ADD COLUMN expires_at INTEGER NOT NULL DEFAULT 0")
                conn.execute("UPDATE members SET expires_at=? WHERE revoked=0",
                             (self.deadline(DEFAULT_HOURS),))
                conn.execute("CREATE INDEX record_state ON records(tenant_id,state,created_at,id)")
                conn.execute("PRAGMA user_version=3")

    def deadline(self, hours):
        if type(hours) is not int or not 1 <= hours <= 168:
            raise ValueError("Credential lifetime must be 1 to 168 hours")
        return int(self.clock()) + hours * 3600

    def ready(self):
        if not self.path.is_file() or self.path.is_symlink():
            return False
        with self.transaction() as conn:
            if conn.execute("PRAGMA user_version").fetchone()[0] != VERSION:
                return False
            for table in ("tenants", "members", "records", "templates", "changes", "audit"):
                conn.execute(f"SELECT 1 FROM {table} LIMIT 0")
            return True

    @staticmethod
    def change(conn, tenant, actor, action, subject):
        conn.execute("INSERT INTO changes(tenant_id,actor,action,subject) VALUES(?,?,?,?)",
                     (tenant,actor,action,subject))

    @staticmethod
    def tenant_state(conn, tenant):
        row = conn.execute("SELECT state FROM tenants WHERE id=?", (tenant,)).fetchone()
        if row is None:
            raise Missing()
        return row["state"]

    def configure(self, tenant, setting, value):
        with self.transaction(write=True) as conn:
            state = self.tenant_state(conn, tenant)
            if state == "archived":
                raise Forbidden()
            if setting == "name":
                conn.execute("UPDATE tenants SET name=? WHERE id=?", (text_field(value),tenant))
            elif setting == "state" and value in {"active","suspended","archived"}:
                if value == "archived" and state != "suspended":
                    raise Forbidden()
                conn.execute("UPDATE tenants SET state=? WHERE id=?", (value,tenant))
                if value == "archived":
                    conn.execute("UPDATE members SET revoked=1 WHERE tenant_id=?", (tenant,))
            else:
                raise ValueError("Invalid setting")
            self.change(conn,tenant,"operator","rename" if setting=="name" else value,tenant)

    def set_role(self, tenant, member, role):
        if role not in ROLES:
            raise ValueError("Invalid role")
        with self.transaction(write=True) as conn:
            if self.tenant_state(conn,tenant) != "active":
                raise Forbidden()
            if not conn.execute("UPDATE members SET role=? WHERE tenant_id=? AND id=? AND revoked=0",
                                (role,tenant,member)).rowcount:
                raise Missing()
            self.change(conn,tenant,"operator","role:"+role,member)

    def history(self, tenant):
        with self.transaction() as conn:
            self.tenant_state(conn,tenant)
            return [dict(r) for r in conn.execute(
                "SELECT actor,action,subject,recorded_at FROM changes WHERE tenant_id=? "
                "ORDER BY seq DESC LIMIT 100", (tenant,))]

    @staticmethod
    def template(conn, tenant, category):
        row = conn.execute("SELECT version,label FROM templates WHERE tenant_id=? AND category=? "
                           "ORDER BY version DESC LIMIT 1", (tenant,category)).fetchone()
        return dict(row) if row else {"version":1, "label":category.replace("_"," ")}

    def templates(self, token):
        with self.transaction() as conn:
            actor = self.principal(conn,token)
            return {key:self.template(conn,actor["tenant_id"],key) for key in sorted(CATEGORIES)}

    def set_label(self, token, category, label):
        if not isinstance(category,str) or category not in CATEGORIES:
            raise ValueError("Invalid category")
        label = text_field(label,48)
        with self.transaction(write=True) as conn:
            actor = self.principal(conn,token,{"admin"})
            tenant = actor["tenant_id"]
            old = self.template(conn,tenant,category)
            if label == old["label"]:
                return old
            version = old["version"] + 1
            if version > 100:
                raise ValueError("Template version limit")
            conn.execute("INSERT INTO templates VALUES(?,?,?,?)", (tenant,category,version,label))
            self.change(conn,tenant,actor["id"],"label",f"{category}:{version}")
            return {"version":version,"label":label}

    def create_tenant(self, name):
        tenant = uuid.uuid4().hex
        with self.transaction(write=True) as conn:
            conn.execute("INSERT INTO tenants(id,name) VALUES (?,?)", (tenant, text_field(name)))
            self.change(conn,tenant,"operator","create",tenant)
        return tenant

    def provision(self, tenant, name, role, hours=DEFAULT_HOURS):
        if role not in ROLES:
            raise ValueError("Invalid role")
        member = uuid.uuid4().hex
        token = secrets.token_urlsafe(32)
        with self.transaction(write=True) as conn:
            if self.tenant_state(conn,tenant) != "active":
                raise Forbidden()
            conn.execute("INSERT INTO members(id,tenant_id,name,role,token_hash,expires_at) "
                         "VALUES (?,?,?,?,?,?)",
                         (member,tenant,text_field(name),role,digest(token),self.deadline(hours)))
            self.change(conn,tenant,"operator","provision:"+role,member)
        return member, token

    def rotate(self, tenant, member, hours=DEFAULT_HOURS):
        token = secrets.token_urlsafe(32)
        with self.transaction(write=True) as conn:
            if self.tenant_state(conn,tenant) != "active":
                raise Forbidden()
            changed = conn.execute(
                "UPDATE members SET token_hash=?,expires_at=? "
                "WHERE tenant_id=? AND id=? AND revoked=0",
                (digest(token),self.deadline(hours),tenant,member)).rowcount
            if not changed:
                raise Missing()
            self.change(conn,tenant,"operator","rotate",member)
        return token

    def revoke(self, tenant, member):
        with self.transaction(write=True) as conn:
            changed = conn.execute("UPDATE members SET revoked=1 WHERE tenant_id=? AND id=? AND revoked=0",
                                   (tenant,member)).rowcount
            if not changed:
                raise Missing()
            self.change(conn,tenant,"operator","revoke",member)

    def principal(self, conn, token, roles=ROLES):
        if not isinstance(token, str) or not TOKEN.fullmatch(token):
            raise Denied()
        member = conn.execute(
            "SELECT m.id,m.tenant_id,m.name,m.role,m.expires_at,t.name AS tenant_name "
            "FROM members m JOIN tenants t ON m.tenant_id=t.id "
            "WHERE m.token_hash=? AND m.revoked=0 AND t.state='active' AND m.expires_at>?",
            (digest(token),int(self.clock()))).fetchone()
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
                f"SELECT {RECORD_FIELDS} FROM records WHERE tenant_id=? "
                "ORDER BY created_at DESC,id DESC LIMIT ? OFFSET ?",
                (actor["tenant_id"],limit,offset))]

    def search(self, token, query, state, category, limit, offset):
        """Read a page and its summary from the same tenant snapshot."""
        if (type(limit) is not int or not 1 <= limit <= 100 or
                type(offset) is not int or not 0 <= offset <= 100000 or
                not isinstance(state, str) or state not in ("", "draft", "archived") or
                not isinstance(category, str) or (category and category not in CATEGORIES)):
            raise ValueError("Invalid filter")
        query = text_field(query, 120).casefold() if query != "" else ""
        with self.transaction() as conn:
            tenant = self.principal(conn, token)["tenant_id"]
            summary = {"draft": 0, "archived": 0}
            for row in conn.execute(
                    "SELECT state,count(*) AS total FROM records WHERE tenant_id=? GROUP BY state",
                    (tenant,)):
                summary[row["state"]] = row["total"]
            conditions = ["tenant_id=?"]
            values = [tenant]
            if state:
                conditions.append("state=?")
                values.append(state)
            if category:
                conditions.append("category=?")
                values.append(category)
            if query:
                # Treat % and _ literally. SQLite lower() only handles ASCII.
                conn.create_function("fold", 1, str.casefold, deterministic=True)
                conditions.append("instr(fold(title),?)>0")
                values.append(query)
            where = " AND ".join(conditions)
            matched = conn.execute("SELECT count(*) FROM records WHERE " + where, values).fetchone()[0]
            # Archiving the last draft on a page can remove that page.
            start = min(offset, max(0, (matched - 1) // limit) * limit)
            rows = conn.execute(
                f"SELECT {RECORD_FIELDS} FROM records WHERE {where} "
                "ORDER BY created_at DESC,id DESC LIMIT ? OFFSET ?", (*values, limit, start))
            return {"records": [dict(row) for row in rows], "matched": matched,
                    "summary": summary, "offset": start}

    def get_record(self, token, record):
        with self.transaction() as conn:
            actor = self.principal(conn, token)
            row = conn.execute(f"SELECT {RECORD_FIELDS} FROM records "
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
            template = self.template(conn,tenant,category)
            conn.execute("INSERT INTO records(tenant_id,id,title,category,template_version,display_label) "
                         "VALUES (?,?,?,?,?,?)",
                         (tenant,record,title,category,template["version"],template["label"]))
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
