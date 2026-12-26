"""Architectural DAG & isolation invariants enforced by AST inspection."""

from __future__ import annotations

import ast
import subprocess
import sys
from pathlib import Path

SRC_ROOT = Path(__file__).resolve().parents[1] / "src" / "recovery"


def _imported_modules(py_file: Path) -> set[str]:
    """Return resolved absolute module paths imported by *py_file*."""
    tree = ast.parse(py_file.read_text(encoding="utf-8"), filename=str(py_file))
    rel_parts = py_file.relative_to(SRC_ROOT.parent).with_suffix("").parts
    pkg_parts = rel_parts[:-1] if rel_parts[-1] != "__init__" else rel_parts[:-1]
    modules: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                modules.add(alias.name)
        elif isinstance(node, ast.ImportFrom):
            if node.level == 0 and node.module is not None:
                modules.add(node.module)
            elif node.level > 0:
                base_len = len(pkg_parts) - (node.level - 1)
                base = ".".join(pkg_parts[: max(base_len, 0)])
                if node.module:
                    target = f"{base}.{node.module}" if base else node.module
                else:
                    target = base
                modules.add(target)
                for alias in node.names:
                    modules.add(f"{target}.{alias.name}" if target else alias.name)
    return modules


def _iter_py(subdir: Path) -> list[Path]:
    return sorted(p for p in subdir.rglob("*.py") if "__pycache__" not in p.parts)


def test_only_ksp_layer_imports_krpc() -> None:
    violations: list[str] = []
    for path in _iter_py(SRC_ROOT):
        if "ksp" in path.relative_to(SRC_ROOT).parts:
            continue
        for mod in _imported_modules(path):
            if mod == "krpc" or mod.startswith("krpc."):
                violations.append(f"{path.relative_to(SRC_ROOT)} imports {mod}")
    assert not violations, "\n".join(violations)


def test_guidance_never_imports_missions_or_ksp() -> None:
    violations: list[str] = []
    for path in _iter_py(SRC_ROOT / "guidance"):
        for mod in _imported_modules(path):
            if mod.startswith(("recovery.missions", "recovery.ksp")):
                violations.append(f"{path.relative_to(SRC_ROOT)} imports {mod}")
    assert not violations, "\n".join(violations)


def test_missions_never_imports_ksp() -> None:
    violations: list[str] = []
    for path in _iter_py(SRC_ROOT / "missions"):
        for mod in _imported_modules(path):
            if mod.startswith("recovery.ksp"):
                violations.append(f"{path.relative_to(SRC_ROOT)} imports {mod}")
    assert not violations, "\n".join(violations)


def test_guidance_subpackage_dag() -> None:
    violations: list[str] = []
    for path in _iter_py(SRC_ROOT / "guidance" / "dynamics"):
        for mod in _imported_modules(path):
            if mod.startswith(
                (
                    "recovery.guidance.planning",
                    "recovery.guidance.control",
                    "recovery.guidance.modes",
                )
            ):
                violations.append(f"{path.relative_to(SRC_ROOT)} imports {mod}")
    for path in _iter_py(SRC_ROOT / "guidance" / "planning"):
        for mod in _imported_modules(path):
            if mod.startswith(("recovery.guidance.control", "recovery.guidance.modes")):
                violations.append(f"{path.relative_to(SRC_ROOT)} imports {mod}")
    for path in _iter_py(SRC_ROOT / "guidance" / "control"):
        for mod in _imported_modules(path):
            if mod.startswith("recovery.guidance.modes"):
                violations.append(f"{path.relative_to(SRC_ROOT)} imports {mod}")
    assert not violations, "\n".join(violations)


def test_lazy_import_of_heavy_backends() -> None:
    code = (
        "import sys, recovery, recovery.guidance, recovery.guidance.modes, recovery.missions; "
        "assert 'openscvx' not in sys.modules and 'jax' not in sys.modules"
    )
    res = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True)
    assert res.returncode == 0, f"stdout={res.stdout}\nstderr={res.stderr}"
