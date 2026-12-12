"""Onroad UI code must not slice capnp message lists directly.

pycapnp lists support indexing and iteration but not slices: `model.laneLines[:4]` raises
"TypeError: an integer is required" on the device, which crashed the ui process every
frame of the Model view. Copy the list first: `list(model.laneLines)[:4]`.
"""
import ast
from pathlib import Path

UI_ROOT = Path(__file__).resolve().parents[1]
FILES = sorted((UI_ROOT / "onroad").glob("*.py")) + sorted((UI_ROOT / "mici" / "onroad").glob("*.py"))
# Names that hold capnp readers in these files.
MESSAGE_ROOTS = {"model", "radar", "radar_state", "lead", "lead_one", "lead_two", "msg", "plan", "car_state", "sm"}


def _root_name(node):
  while isinstance(node, (ast.Attribute, ast.Subscript)):
    node = node.value
  return node.id if isinstance(node, ast.Name) else None


def _message_slices(path):
  tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
  for node in ast.walk(tree):
    if (isinstance(node, ast.Subscript) and isinstance(node.slice, ast.Slice)
        and isinstance(node.value, (ast.Attribute, ast.Subscript))
        and _root_name(node.value) in MESSAGE_ROOTS):
      yield f"{path.relative_to(UI_ROOT)}:{node.lineno}: {ast.unparse(node)}"


def test_files_found():
  assert any(p.name == "model_scene_renderer.py" for p in FILES)


def test_no_direct_slices_of_message_lists():
  found = [hit for path in FILES for hit in _message_slices(path)]
  assert not found, "slice a list() copy instead:\n" + "\n".join(found)
