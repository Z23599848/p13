import sqlite3
import tempfile
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from unittest.mock import patch

from fastapi.testclient import TestClient

from workspace.api import create_app
from workspace.limits import Limits
from workspace.store import Store, SCHEMA, Forbidden, Denied, Missing, digest


class DeliveryTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.store = Store(Path(temp.name) / "sample.sqlite")
        self.store.initialise()
        self.a = self.store.create_tenant("A")
        self.b = self.store.create_tenant("B")
        self.admin, self.key = self.store.provision(self.a,"Admin","admin")
        self.viewer, self.read = self.store.provision(self.a,"Viewer","viewer")
        _, self.other = self.store.provision(self.b,"Other","admin")
        self.client = TestClient(create_app(self.store))

    def auth(self, key):
        return {"Authorization":"Bearer " + key}

    def test_lifecycle_and_operator_attribution(self):
        s = self.store
        with self.assertRaises(Missing):
            s.set_role(self.b,self.viewer,"admin")
        with self.assertRaises(ValueError):
            s.configure(self.a,"name"," ")
        s.configure(self.a,"name","New")
        self.assertEqual(s.identity(self.read)["tenant_name"],"New")
        s.set_role(self.a,self.viewer,"editor")
        s.create_record(self.read,"New draft","other")
        s.set_role(self.a,self.viewer,"viewer")
        with self.assertRaises(Forbidden):
            s.create_record(self.read,"Denied draft","other")
        with self.assertRaises(Forbidden):
            s.configure(self.a,"state","archived")
        s.configure(self.a,"state","suspended")
        with self.assertRaises(Denied):
            s.identity(self.key)
        with self.assertRaises(Forbidden):
            s.provision(self.a,"Denied","viewer")
        s.configure(self.a,"state","active")
        self.assertEqual(s.identity(self.key)["role"],"admin")
        s.configure(self.a,"state","suspended")
        s.configure(self.a,"state","archived")
        with self.assertRaises(Forbidden):
            s.configure(self.a,"state","active")
        with self.assertRaises(Denied):
            s.identity(self.read)
        self.assertEqual(s.history(self.a)[0]["actor"],"operator")
        self.assertNotIn(self.viewer,str(s.history(self.b)))
        self.assertEqual(s.identity(self.other)["tenant_name"],"B")

    def test_template_snapshot_and_permissions(self):
        s = self.store
        first = s.create_record(self.key,"Old","other")
        path = "/v1/templates/other"
        for key,status in [(self.read,403),(self.key,200)]:
            response = self.client.put(path,headers=self.auth(key),json={"label":"Sample"})
            self.assertEqual(response.status_code,status)
        for body in [{"label":"x"*49},{"label":"X","tenant":self.b},{"label":"\u200d"}]:
            self.assertEqual(self.client.put(path,headers=self.auth(self.key),json=body).status_code,400)
        second = s.create_record(self.key,"New","other")
        self.assertEqual(s.get_record(self.key,first)["display_label"],"other")
        self.assertEqual(s.get_record(self.key,second)["template_version"],2)
        self.assertEqual(s.templates(self.other)["other"]["version"],1)
        self.assertEqual(s.history(self.a)[0]["actor"],self.admin)

    def test_legacy_upgrade_repeat_and_unknown_version(self):
        legacy = Store(self.store.path.parent / "legacy.sqlite")
        with legacy.transaction() as conn:
            conn.executescript(SCHEMA)
            conn.execute("INSERT INTO tenants VALUES('a','A')")
            conn.execute("INSERT INTO members VALUES('m','a','M','viewer',?,0)",(digest(self.read),))
            conn.execute("INSERT INTO records(tenant_id,id,title,category) VALUES('a','r','Old','parcel_delivery')")
        self.assertFalse(legacy.ready())
        legacy.initialise()
        legacy.initialise()
        self.assertEqual(legacy.get_record(self.read,"r")["display_label"],"parcel delivery")
        with legacy.transaction() as conn:
            conn.execute("PRAGMA user_version=999")
        with self.assertRaises(ValueError):
            legacy.initialise()
        self.assertFalse(legacy.ready())

    def test_same_origin_assets_and_errors(self):
        for path in ("/","/workspace.css","/workspace.js"):
            response = self.client.get(path)
            self.assertEqual(response.status_code,200)
            self.assertEqual(response.headers["cache-control"],"no-store")
            self.assertIn("frame-ancestors 'none'",response.headers["content-security-policy"])
        headers = {**self.auth(self.key),"Origin":"http://testserver"}
        self.assertEqual(self.client.post("/v1/records",headers=headers,
                         json={"category":"other","title":"Demo"}).status_code,201)
        headers["Origin"] = "http://localhost:8001"
        self.assertEqual(self.client.get("/v1/me",headers=headers).status_code,403)
        self.assertEqual(self.client.get("/v1/me",headers=[
            ("Authorization","Bearer "+self.key),("Authorization","Bearer "+self.other)]).status_code,401)

    def test_availability_and_redaction(self):
        self.assertEqual(self.client.get("/readyz").json(),{"status":"ready"})
        with patch.object(self.store,"ready",return_value=False):
            self.assertEqual(self.client.get("/readyz").status_code,503)
            self.assertEqual(self.client.get("/healthz").json(),{"status":"alive"})
        with patch.object(self.store,"identity",side_effect=sqlite3.OperationalError(self.key)):
            with self.assertLogs("uvicorn.error",level="ERROR") as logs:
                response = self.client.get("/v1/me",headers=self.auth(self.key))
            self.assertEqual(response.status_code,503)
            self.assertNotIn(self.key,response.text+str(logs.output))

    def test_member_and_tenant_windows(self):
        now = [5]
        client = TestClient(create_app(self.store,Limits(2,3,lambda:now[0])))
        def get(key):
            return client.get("/v1/me",headers=self.auth(key))
        for key,status in [(self.key,200),(self.key,200),(self.key,429),(self.read,200),
                           (self.read,429),(self.other,200)]:
            response = get(key)
            self.assertEqual(response.status_code,status)
            if status == 429:
                self.assertEqual(response.headers["retry-after"],"55")
                self.assertEqual(response.json(),{"detail":"Retry later"})
        now[0] = 60
        self.assertEqual(get(self.read).status_code,200)

    def test_concurrent_quota(self):
        limits = Limits(20,70,lambda:7)
        actors = [{"tenant_id":"a","id":str(i % 5)} for i in range(500)]
        with ThreadPoolExecutor(max_workers=12) as pool:
            results = list(pool.map(limits.retry_after,actors))
        self.assertEqual(results.count(0),70)
        self.assertEqual(results.count(53),430)
