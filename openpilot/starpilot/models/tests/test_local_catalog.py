"""Models built on this comma: listed beside the downloaded catalog, hash-checked, and never downloaded or overridden."""
import hashlib
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

from openpilot.starpilot.models.catalog import ARTIFACT_ABI, CATALOG_PATH, MANIFEST_VERSION, model_entries, resolve_selection
from openpilot.starpilot.models.manager import LOCAL_CATALOG, ModelError, ModelManager, atomic_json, catalog, verified_artifact

SCRIPT = Path(__file__).resolve().parents[4] / "scripts/install_upstream_model.py"


def load_installer():
  spec = importlib.util.spec_from_file_location("install_upstream_model", SCRIPT)
  module = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(module)
  return module


class LocalCatalogTests(unittest.TestCase):
  def setUp(self):
    self.temp = tempfile.TemporaryDirectory()
    self.addCleanup(self.temp.cleanup)
    self.root = Path(self.temp.name)
    self.installer = load_installer()
    self.model = self.installer.UPSTREAM
    self.artifact = self.root / self.model["id"] / f"{self.model['id']}_driving_tinygrad.pkl"
    self.artifact.parent.mkdir(parents=True)
    self.artifact.write_bytes(b"compiled on this comma")

  def register(self):
    self.installer.register(self.root, self.model, self.artifact, {"driving_supercombo.onnx": self.model["onnx_sha256"]})

  def test_registered_model_is_listed_selectable_and_hash_checked(self):
    self.register()
    entries = catalog(self.root)
    row = entries[self.model["id"]]
    self.assertTrue(row["local"])
    self.assertEqual((row["name"], row["version"], row["artifact_format"]), (self.model["name"], "v16", ARTIFACT_ABI))
    self.assertEqual(verified_artifact(self.model["id"], entries, self.root), self.artifact)
    self.assertEqual(resolve_selection(self.model["id"], root=self.root).model_id, self.model["id"])
    self.assertIn(self.model["id"], model_entries(self.root))

    self.artifact.write_bytes(b"changed after it was validated")
    self.assertIsNone(verified_artifact(self.model["id"], catalog(self.root), self.root))

  def test_catalog_refresh_keeps_local_model(self):
    self.register()
    online = json.loads(CATALOG_PATH.read_text())
    online["manifest_version"] = MANIFEST_VERSION
    atomic_json(self.root / "catalog.json", online)
    self.assertIn(self.model["id"], catalog(self.root))

  def test_published_model_wins_and_bad_files_are_ignored(self):
    self.register()
    document = json.loads((self.root / LOCAL_CATALOG).read_text())
    published = json.loads(CATALOG_PATH.read_text())["models"][0]["id"]
    document["models"].append({**document["models"][0], "id": published})
    atomic_json(self.root / LOCAL_CATALOG, document)
    self.assertNotIn("local", catalog(self.root)[published])

    (self.root / LOCAL_CATALOG).write_text("not json")
    self.assertNotIn(self.model["id"], catalog(self.root))

  def test_reinstall_replaces_its_own_row(self):
    self.register()
    self.artifact.write_bytes(b"rebuilt")
    self.register()
    rows = json.loads((self.root / LOCAL_CATALOG).read_text())["models"]
    self.assertEqual([row["id"] for row in rows], [self.model["id"]])
    self.assertEqual(rows[0]["artifact_sha256"], hashlib.sha256(b"rebuilt").hexdigest())

  def test_local_model_is_never_downloaded(self):
    self.register()
    manager = ModelManager(root=self.root, parked=lambda: True, gpu_present=lambda: False,
                           opener=lambda url, timeout: (_ for _ in ()).throw(AssertionError(url)))
    self.addCleanup(manager.close)
    entry = catalog(self.root)[self.model["id"]]
    with self.assertRaises(ModelError):
      manager._download(self.model["id"], entry)
    status = next(m for m in manager.snapshot()["models"] if m["value"] == self.model["id"])
    self.assertEqual((status["local"], status["downloadAvailable"], status["installed"] or status["checking"]), (True, False, True))


if __name__ == "__main__":
  unittest.main()
