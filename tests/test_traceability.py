import copy
import json
import unittest
from tools.traceability import ROOT, validate


class TraceabilityTests(unittest.TestCase):
    def setUp(self):
        self.manifest = json.loads((ROOT / "docs/requirements.json").read_text())

    def test_actual_registry(self):
        report = validate(ROOT, self.manifest)
        self.assertEqual(report["status"], "references_valid")
        self.assertEqual(report["requirements"], 17)
        self.assertEqual(report["counts"]["blocked"], 1)
        self.assertEqual(report["counts"]["manual_pending"], 3)

    def test_missing_reference(self):
        self.manifest["requirements"][0]["tests"][0]["name"] = "test_nonexistent"
        with self.assertRaisesRegex(ValueError, "Missing or duplicate test"):
            validate(ROOT, self.manifest)

    def test_outside_scope_reference(self):
        self.manifest["requirements"][0]["tests"][0]["path"] = "../other.py"
        with self.assertRaisesRegex(ValueError, "Unsupported test path"):
            validate(ROOT, self.manifest)

    def test_duplicate_requirement_and_reference(self):
        changed = copy.deepcopy(self.manifest)
        changed["requirements"].append(changed["requirements"][0])
        with self.assertRaisesRegex(ValueError, "duplicate requirement"):
            validate(ROOT, changed)
        row = self.manifest["requirements"][0]
        row["tests"].append(row["tests"][0])
        with self.assertRaisesRegex(ValueError, "duplicate test"):
            validate(ROOT, self.manifest)

    def test_cannot_claim_model_validation(self):
        next(r for r in self.manifest["requirements"] if r["id"] == "MODEL-01")["status"] = "manual_pending"
        with self.assertRaisesRegex(ValueError, "Model gate"):
            validate(ROOT, self.manifest)

    def test_model_gate_must_exist(self):
        self.manifest["requirements"] = [r for r in self.manifest["requirements"] if r["id"] != "MODEL-01"]
        with self.assertRaisesRegex(ValueError, "Missing explicit model gate"):
            validate(ROOT, self.manifest)

    def test_automation_requires_a_test(self):
        self.manifest["requirements"][0]["tests"] = []
        with self.assertRaisesRegex(ValueError, "Automated requirements"):
            validate(ROOT, self.manifest)
