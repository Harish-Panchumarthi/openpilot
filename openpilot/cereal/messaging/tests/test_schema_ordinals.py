"""Every schema field number is used once and without gaps.

A merge can add the same field number on both sides without a git conflict; Cap'n Proto then refuses the
whole schema and every process dies at startup (the comma stays on its boot logo).
"""
from collections import defaultdict
from pathlib import Path
import re

import pytest

CEREAL = Path(__file__).resolve().parents[2]
SCHEMAS = [CEREAL / "log.capnp", CEREAL / "custom.capnp", CEREAL / "deprecated.capnp",
           CEREAL.parents[1] / "opendbc_repo" / "opendbc" / "car" / "car.capnp"]
TOKEN = re.compile(r"(struct\s+(\w+)[^{]*\{)|(enum\s+(\w+)[^{]*\{)|(\w+\s*:\s*(?:group|union)\s*\{)|(union\s*\{)|(\{)|(\})|(\b(\w+)\s+@(\d+)\b)")


def ordinal_problems(text: str) -> list[str]:
  text = re.sub(r"#[^\n]*", "", text)
  stack, problems = [], []
  for m in TOKEN.finditer(text):
    if m.group(1) or m.group(3):
      stack.append(("struct" if m.group(1) else "enum", m.group(2) or m.group(4), defaultdict(list)))
    elif m.group(5) or m.group(6) or m.group(7):
      stack.append(("inner", None, None))  # groups and unions share their struct's numbers
    elif m.group(8):
      kind, name, ordinals = stack.pop()
      if kind != "inner" and ordinals:
        problems += [f"{kind} {name}: @{n} used by {names}" for n, names in ordinals.items() if len(names) > 1]
        missing = sorted(set(range(max(ordinals) + 1)) - set(ordinals))
        if missing:
          problems.append(f"{kind} {name}: missing @{missing}")
    elif m.group(9):
      owner = next(entry for entry in reversed(stack) if entry[0] != "inner")
      owner[2][int(m.group(11))].append(m.group(10))
  return problems


@pytest.mark.parametrize("schema", [path for path in SCHEMAS if path.exists()], ids=lambda path: path.name)
def test_field_numbers_unique_and_contiguous(schema):
  assert ordinal_problems(schema.read_text()) == []


def test_detects_merge_collision():
  assert ordinal_problems("struct A { x @0 :Bool; y @1 :Bool; z @1 :Bool; }") == ["struct A: @1 used by ['y', 'z']"]
  assert ordinal_problems("struct A { x @0 :Bool; g :group { y @2 :Bool; } }") == ["struct A: missing @[1]"]
