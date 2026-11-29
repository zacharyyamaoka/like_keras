"""Zach, 2026-11-29: "lets call hwi just hw and it should be hw_out, etc..."

WHY: a hardware interface's local name is `hw`, and its output is `hw_out`. This spec scans the identifiers
in every example and doc snippet, so an `hwi` name can't come back. Class names (`TwinJointHwi`) and the
`twin_vs_real_hwi.py` module name are public API and out of scope.
"""

from __future__ import annotations

import ast
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
HWI_NAME = re.compile(r"(^|_)hwi($|_)")


def _identifiers(tree: ast.AST):
    for node in ast.walk(tree):
        if isinstance(node, ast.Name):
            yield node.id, node.lineno
        elif isinstance(node, ast.arg):
            yield node.arg, node.lineno
        elif isinstance(node, ast.Attribute):
            yield node.attr, node.lineno
        elif isinstance(node, ast.keyword) and node.arg:
            yield node.arg, node.value.lineno
        elif isinstance(node, ast.Constant) and isinstance(node.value, str) and node.value.isidentifier():
            yield node.value, node.lineno  # node names passed as strings, e.g. add(..., name="joint_hw")


def test_no_example_names_a_hardware_interface_hwi():
    offenders = []
    for path in sorted((ROOT / "examples").rglob("*.py")):
        tree = ast.parse(path.read_text(), filename=str(path))
        for name, line in _identifiers(tree):
            if HWI_NAME.search(name):
                offenders.append(f"{path.relative_to(ROOT)}:{line}: {name}")
    assert not offenders, "rename to hw / hw_out:\n" + "\n".join(offenders)


def test_no_doc_code_block_names_a_hardware_interface_hwi():
    offenders = []
    for path in [ROOT / "README.md", ROOT / "CONTRACT.md", *sorted((ROOT / "docs").rglob("*.md"))]:
        if not path.exists():
            continue
        for block in re.findall(r"```python\n(.*?)```", path.read_text(), flags=re.S):
            for line in block.splitlines():
                if re.search(r"\b(\w+_)?hwi(_\w+)?\s*[=(.,:)]", line) and "_hwi.py" not in line:
                    offenders.append(f"{path.relative_to(ROOT)}: {line.strip()}")
    assert not offenders, "rename to hw / hw_out:\n" + "\n".join(offenders)


def test_the_check_catches_an_hwi_name():
    tree = ast.parse("joint_hwi = TwinJointHwi()\nhwi_out = hwi(x)\n")
    names = [name for name, _ in _identifiers(tree) if HWI_NAME.search(name)]
    assert names == ["joint_hwi", "hwi_out", "hwi"]
