"""The parity scripts of ``tests/scripts/`` (S18 SCR-11) with the installed module.

The same scripts run through ``amg-cli run`` in the CI golden job (``crates/amg-cli/tests/
scripts.rs``, which also compares the SOL-29 twins with their Rust scripts); here they run in a
plain ``python`` with the wheel, so a script that only works embedded is caught.
"""

import json
import pathlib
import subprocess
import sys

import pytest

from conftest import needs_solids

SCRIPTS = pathlib.Path(__file__).resolve().parents[4] / "tests" / "scripts"


def scripts() -> list[pathlib.Path]:
    return sorted(p for p in SCRIPTS.glob("*.py") if not p.name.startswith("_"))


def test_the_scripts_folder_is_found():
    assert scripts(), SCRIPTS


@needs_solids
@pytest.mark.parametrize("script", scripts(), ids=lambda p: p.stem)
def test_script_runs_with_the_wheel(script, tmp_path):
    report = tmp_path / "report.json"
    out = tmp_path / "design.amg"
    r = subprocess.run(
        [sys.executable, str(script), "--report", str(report), "--out", str(out)],
        capture_output=True,
        text=True,
        timeout=600,
    )
    assert r.returncode == 0, f"{r.stdout}\n{r.stderr}"
    data = json.loads(report.read_text(encoding="utf-8"))
    assert data["bodies"], data
    assert all(b["volume"] > 0 for b in data["bodies"]), data
