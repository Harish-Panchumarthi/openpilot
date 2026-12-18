#!/usr/bin/env python3
"""Build openpilot 1.0's driving model (Scarab, Dec 14 2026) on this comma and add it to the model list.

Run it over SSH while parked:  python3 /data/openpilot/scripts/install_upstream_model.py

It downloads the ONNX from comma's public model storage and checks its hash, compiles it with StarPilot's
compiler, runs the synthetic validation, then copies the artifact into the model folder and records its hash
in local-catalog.json. The model list then shows it next to the downloaded models. Nothing is selected or
replaced: pick it on the Models page for the next drive.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import urllib.request

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))

from openpilot.starpilot.models.catalog import ARTIFACT_ABI, COMPILER_REVISION, GENERATION, MANIFEST_VERSION
from openpilot.starpilot.models.manager import (
  LOCAL_CATALOG, ROOT, ModelError, atomic_json, read_json, state_lock, validate_manifest,
)

# openpilot 1.0's driving model. Same inputs and outputs as Crumbly Cheddar, so it runs as behavior v16.
UPSTREAM = {
  "id": "scarab-1-0",
  "name": "Scarab (openpilot 1.0)",
  "version": "v16",
  "series": "OP Series",
  "released": "2026-12-14",
  "source_url": "https://github.com/commaai/openpilot/commit/64dce15d2592b306701995c1ab32ed09e2802be0",
  "onnx_sha256": "586696c9557db8523c1bf47d21e6dcb6bfd7a6076eab39e550dbaa21cf80840c",
  "onnx_size": 69699274,
}
LFS_URL = "https://huggingface.co/buckets/commaai/openpilot-lfs/resolve/sha256/{oid}"
SOURCE_NAME = "driving_supercombo.onnx"


def sha256_file(path: Path) -> str:
  with path.open("rb") as stream:
    return hashlib.file_digest(stream, "sha256").hexdigest()


def parked() -> bool:
  try:
    from openpilot.common.params import Params
    return not Params().get_bool("IsOnroad")
  except Exception:
    return True  # off the device there is no drive to interrupt


def download(url: str, destination: Path, size: int, sha256: str) -> None:
  if destination.is_file() and destination.stat().st_size == size and sha256_file(destination) == sha256:
    print(f"Using the already downloaded {destination.name}")
    return
  destination.parent.mkdir(parents=True, exist_ok=True)
  digest, received = hashlib.sha256(), 0
  with tempfile.NamedTemporaryFile(dir=destination.parent, prefix=".download-", delete=False) as out:
    temporary = Path(out.name)
    try:
      with urllib.request.urlopen(url, timeout=60) as response:
        while chunk := response.read(1024 * 1024):
          received += len(chunk)
          if received > size:
            raise ModelError("Download is larger than the model")
          out.write(chunk)
          digest.update(chunk)
          print(f"\rDownloading {SOURCE_NAME}: {received * 100 // size}%", end="", flush=True)
      print()
      if received != size or digest.hexdigest() != sha256:
        raise ModelError("Downloaded model did not match openpilot 1.0's hash; discarded")
      out.flush()
      temporary.replace(destination)
    finally:
      temporary.unlink(missing_ok=True)


def register(root: Path, model: dict, artifact: Path, receipt_sha: dict) -> None:
  row = {"id": model["id"], "name": model["name"], "version": model["version"], "series": model["series"],
         "released": model["released"], "source_url": model["source_url"], "artifact_format": ARTIFACT_ABI,
         "artifact_sha256": sha256_file(artifact), "artifact_size": artifact.stat().st_size, "artifact_chunk_count": 0,
         "source_sha256": receipt_sha}
  path = root / LOCAL_CATALOG
  with state_lock(root):
    try:
      document = read_json(path)
      validate_manifest(document)
    except (OSError, ValueError, TypeError):
      document = {}
    models = [entry for entry in document.get("models", []) if isinstance(entry, dict) and entry.get("id") != model["id"]]
    document = {"generation": GENERATION, "compiler_revision": COMPILER_REVISION, "artifact_abi": ARTIFACT_ABI,
                "manifest_version": MANIFEST_VERSION, "models": [*models, row]}
    validate_manifest(document)
    atomic_json(path, document)


def main(argv=None) -> int:
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument("--work-dir", type=Path, default=Path("/data/openpilot-upstream-model"))
  parser.add_argument("--models-root", type=Path, default=ROOT)
  parser.add_argument("--skip-validation", action="store_true", help=argparse.SUPPRESS)
  args = parser.parse_args(argv)
  if not parked():
    print("Park the car and turn it off first: compiling uses the GPU the driving model needs.", file=sys.stderr)
    return 1

  model = UPSTREAM
  source_dir = args.work_dir / "uncompiled" / model["id"]
  output_dir = args.work_dir / "compiled"
  source = source_dir / SOURCE_NAME
  download(LFS_URL.format(oid=model["onnx_sha256"]), source, model["onnx_size"], model["onnx_sha256"])

  print("Compiling; this takes several minutes...")
  subprocess.run([sys.executable, str(REPO / "scripts/model_compiler.py"), "--model", model["id"], "--version", model["version"],
                  "--input-dir", str(args.work_dir / "uncompiled"), "--output-dir", str(output_dir)], cwd=REPO, check=True)
  built = output_dir / f"{model['id']}_driving_tinygrad.pkl"
  receipt = built.with_suffix(".build.json")
  if not args.skip_validation:
    print("Validating the compiled model on synthetic camera frames...")
    subprocess.run([sys.executable, str(REPO / "scripts/validate_driving_model.py"), str(built), "--version", model["version"],
                    "--build-receipt", str(receipt), "--source-dir", str(source_dir)], cwd=REPO, check=True)

  built_receipt = json.loads(receipt.read_text())
  if built_receipt.get("artifact_sha256") != sha256_file(built) or built_receipt.get("artifact_abi") != ARTIFACT_ABI:
    raise ModelError("Compiled model does not match its build receipt")
  destination = args.models_root / model["id"] / built.name
  destination.parent.mkdir(parents=True, exist_ok=True)
  with tempfile.NamedTemporaryFile(dir=destination.parent, prefix=".install-", delete=False) as out:
    temporary = Path(out.name)
  try:
    shutil.copyfile(built, temporary)
    if sha256_file(temporary) != built_receipt["artifact_sha256"]:
      raise ModelError("Model changed while it was installed")
    temporary.replace(destination)
  finally:
    temporary.unlink(missing_ok=True)
  register(args.models_root, model, destination, built_receipt.get("source_sha256", {SOURCE_NAME: model["onnx_sha256"]}))
  print(f"Installed {model['name']}. Select it on the Models page; it runs from the next drive.")
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
