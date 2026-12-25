import tempfile
import unittest
from pathlib import Path
from fastapi.testclient import TestClient
from workspace.api import create_app
from workspace.store import Store, CATEGORIES


class WorkspaceTests(unittest.TestCase):
    def setUp(self):
        self.directory=tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.store=Store(Path(self.directory.name)/"workspace.sqlite")
        self.store.initialise()
        self.a=self.store.create_tenant("Organisation A")
        self.b=self.store.create_tenant("Organisation B")
        self.admin_id,self.admin=self.store.provision(self.a,"Local administrator","admin")
        self.editor_id,self.editor=self.store.provision(self.a,"Editor","editor")
        _,self.viewer=self.store.provision(self.a,"Viewer","viewer")
        _,self.other=self.store.provision(self.b,"Other administrator","admin")
        self.client=TestClient(create_app(self.store))

    def headers(self, token):
        return {"Authorization":"Bearer "+token}

    def create(self, token, category="industrial"):
        response=self.client.post("/v1/records",headers=self.headers(token),
                                  json={"title":"Administrative demonstration","category":category})
        self.assertEqual(response.status_code,201)
        return response.json()["id"]

    def test_authentication_required(self):
        for headers in ({},self.headers("invalid")):
            self.assertEqual(self.client.get("/v1/records",headers=headers).status_code,401)

    def test_categories_and_identity(self):
        for category in sorted(CATEGORIES):
            self.create(self.editor,category)
        response=self.client.get("/v1/records",headers=self.headers(self.viewer)).json()
        self.assertEqual({r["category"] for r in response["records"]},CATEGORIES)
        self.assertEqual(self.client.get("/v1/me",headers=self.headers(self.viewer)).json()["tenant_id"],self.a)

    def test_cross_tenant_read_and_write(self):
        record=self.create(self.editor)
        h=self.headers(self.other)
        self.assertEqual(self.client.get("/v1/records",headers=h).json(),{"records":[]})
        self.assertEqual(self.client.get("/v1/records/"+record,headers=h).status_code,404)
        self.assertEqual(self.client.post("/v1/records/"+record+"/archive",headers=h).status_code,404)
        self.assertEqual(self.client.get("/v1/audit",headers=h).json(),{"events":[]})
        self.assertEqual(self.store.get_record(self.admin,record)["state"],"draft")

    def test_role_enforcement(self):
        record=self.create(self.editor)
        self.assertEqual(self.client.post("/v1/records",headers=self.headers(self.viewer),
                         json={"title":"Denied","category":"other"}).status_code,403)
        for token in (self.viewer,self.editor):
            self.assertEqual(self.client.post("/v1/records/"+record+"/archive",headers=self.headers(token)).status_code,403)
            self.assertEqual(self.client.get("/v1/audit",headers=self.headers(token)).status_code,403)

    def test_atomic_audit_and_idempotent_archive(self):
        record=self.create(self.editor)
        for _ in range(2):
            self.assertEqual(self.client.post("/v1/records/"+record+"/archive",
                             headers=self.headers(self.admin)).status_code,200)
        events=self.store.audit(self.admin)
        self.assertEqual([e["action"] for e in events],["archive","create"])
        self.assertEqual(self.store.get_record(self.admin,record)["state"],"archived")
        self.assertEqual(events[0]["member_id"],self.admin_id)

    def test_revocation(self):
        self.store.revoke(self.a,self.editor_id)
        self.assertEqual(self.client.get("/v1/me",headers=self.headers(self.editor)).status_code,401)
        self.assertEqual(self.client.get("/v1/me",headers=self.headers(self.admin)).status_code,200)

    def test_input_bounds_and_tenant_spoofing(self):
        h=self.headers(self.admin)
        for body in ({"title":"Demo","category":"other","tenant_id":self.b},
                     {"title":"Demo","category":"unknown"},{"title":" ","category":"other"},
                     {"title":"x"*121,"category":"other"},{"title":"Demo","category":[]},
                     {"title":"Demo\nother","category":"other"}):
            self.assertEqual(self.client.post("/v1/records",headers=h,json=body).status_code,400)
        self.assertEqual(self.client.post("/v1/records",headers={**h,"Content-Type":"application/json"},
            content='{"title":"A","title":"B","category":"other"}').status_code,400)
        self.assertEqual(self.client.post("/v1/records",headers={**h,"Content-Type":"application/json"},
            content="x"*4097).status_code,413)
        self.assertEqual(self.store.list_records(self.admin),[])

    def test_origin_and_cache(self):
        h=self.headers(self.admin)
        self.assertEqual(self.client.get("/v1/me",headers={**h,"Origin":"https://example.com"}).status_code,403)
        self.assertEqual(self.client.get("/v1/me",headers={**h,"Host":"example.com"}).status_code,403)
        self.assertEqual(self.client.get("/v1/me",headers=h).headers["cache-control"],"no-store")

    def test_persistence_and_no_plaintext_tokens(self):
        self.create(self.admin)
        store=Store(self.store.path)
        self.assertEqual(len(store.list_records(self.admin)),1)
        self.assertNotIn(self.admin.encode(),self.store.path.read_bytes())
        self.assertEqual(self.store.path.stat().st_mode & 0o777,0o600)

    def test_pagination(self):
        for _ in range(3):
            self.create(self.admin)
        h=self.headers(self.admin)
        a=self.client.get("/v1/records?limit=2",headers=h).json()["records"]
        b=self.client.get("/v1/records?limit=2&offset=2",headers=h).json()["records"]
        self.assertEqual(len(a),2)
        self.assertEqual(len(b),1)
        self.assertNotIn(b[0]["id"],[r["id"] for r in a])
        self.assertEqual(self.client.get("/v1/records?limit=101",headers=h).status_code,422)

    def test_audit_failure_rolls_back_record(self):
        import sqlite3
        with self.store.transaction(write=True) as conn:
            conn.execute("CREATE TRIGGER audit_failure BEFORE INSERT ON audit "
                         "BEGIN SELECT RAISE(ABORT, 'test audit failure'); END")
        with self.assertRaises(sqlite3.IntegrityError):
            self.store.create_record(self.editor,"Rollback demonstration","research")
        self.assertEqual(self.store.list_records(self.admin),[])
        self.assertEqual(self.store.audit(self.admin),[])

    def test_audit_has_no_global_sequence_or_other_tenant_identity(self):
        other_record=self.create(self.other)
        own_record=self.create(self.editor)
        events=self.store.audit(self.admin)
        self.assertEqual(len(events),1)
        self.assertEqual(events[0]["record_id"],own_record)
        self.assertNotEqual(events[0]["record_id"],other_record)
        self.assertNotIn("seq",events[0])
        self.assertNotIn("tenant_id",events[0])
