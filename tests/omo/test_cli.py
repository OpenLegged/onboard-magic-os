"""``python -m omo``: the check command and its exit statuses."""
import json
import os
import subprocess
import sys

import yaml

from omo._cli import main
from tests.omo.conftest import Q1, ROOT, TEMPLATE, complete_document, remove_field


def write_manifest(directory, document) -> str:
    (directory / "adapter.yaml").write_text(yaml.safe_dump(document), encoding="utf-8")
    return str(directory)


def test_check_lists_the_pending_fields_of_a_template(capsys):
    assert main(["adapter", "check", str(TEMPLATE)]) == 2
    out = capsys.readouterr().out
    assert out.startswith("adapter (pending) (pending) (interface (pending))\nready: no\n")
    assert "pending: ownership.acquire.probe\n" in out


def test_check_passes_a_complete_manifest(tmp_path, capsys):
    assert main(["adapter", "check", write_manifest(tmp_path, complete_document())]) == 0
    assert capsys.readouterr().out == "adapter example 1.0.0 (interface 1)\nready: yes\n"


def test_check_json_names_every_pending_field(capsys):
    assert main(["adapter", "check", str(Q1), "--json"]) == 2
    report = json.loads(capsys.readouterr().out)
    assert report["adapter"] == {"id": "q1", "version": "0.0.0", "interface_version": 1}
    assert report["ready"] is False
    assert "ownership.vendor_writers[1].active_if" in report["pending"]


def test_check_fails_naming_the_offending_field(tmp_path, capsys):
    document = complete_document()
    remove_field(document, "ownership.acquire.probe")
    assert main(["adapter", "check", write_manifest(tmp_path, document)]) == 1
    captured = capsys.readouterr()
    assert captured.out == ""
    assert captured.err == (
        "omo: error: ownership.acquire.probe: missing; give a value, or null while it is unverified\n"
    )


def test_module_entry_point_runs_the_cli():
    env = {**os.environ, "PYTHONPATH": str(ROOT / "src")}
    done = subprocess.run(
        [sys.executable, "-m", "omo", "adapter", "check", str(Q1)],
        env=env, capture_output=True, text=True,
    )
    assert done.returncode == 2
    assert done.stdout.startswith("adapter q1 0.0.0 (interface 1)\nready: no\n")
    assert done.stderr == ""
