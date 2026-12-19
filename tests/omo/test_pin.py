"""The pin names a tag and holds its commit: pyproject.toml, uv.lock and omo._pin agree."""
from __future__ import annotations

import re
from pathlib import Path

from omo._pin import BOTLAB_COMMIT, BOTLAB_TAG, REQUIREMENT

ROOT = Path(__file__).resolve().parents[2]


def test_pyproject_names_the_pinned_tag():
    assert f'"{REQUIREMENT}"' in (ROOT / "pyproject.toml").read_text(encoding="utf-8")


def test_lock_holds_the_commit_the_tag_named():
    lock = (ROOT / "uv.lock").read_text(encoding="utf-8")
    source = re.search(r"botlab-python\?rev=([^#\"]+)#([0-9a-f]{40})", lock)
    assert source and source.groups() == (BOTLAB_TAG, BOTLAB_COMMIT), source
