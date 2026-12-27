"""Exercise CMake's pinned header download with offline sources."""

import hashlib
import subprocess
from pathlib import Path

MODULE = Path(__file__).resolve().parents[1] / "cmake" / "FetchOrtHeader.cmake"
HEADER = b"verified header"


def fetch(directory, *sources):
    script = directory / "fetch.cmake"
    urls = " ".join(f'"{source.as_uri()}"' for source in sources)
    script.write_text(
        'cmake_minimum_required(VERSION 3.18)\n'
        f'include("{MODULE.as_posix()}")\n'
        f'omo_fetch_ort_header("header.h" {hashlib.sha256(HEADER).hexdigest()} {urls})\n',
        encoding="utf-8",
    )
    return subprocess.run(
        ["cmake", "-P", script], cwd=directory, capture_output=True, text=True, timeout=10,
    )


def test_fallback_repairs_corrupt_cache_and_allows_offline_reuse(tmp_path):
    header = tmp_path / "header.h"
    header.write_bytes(b"stale cache")
    mirror = tmp_path / "mirror"
    mirror.write_bytes(HEADER)
    result = fetch(tmp_path, tmp_path / "missing", mirror)
    assert result.returncode == 0, result.stderr
    assert header.read_bytes() == HEADER

    mirror.unlink()
    result = fetch(tmp_path, mirror)
    assert result.returncode == 0, result.stderr
    assert header.read_bytes() == HEADER


def test_no_verified_source_leaves_no_header(tmp_path):
    corrupt = tmp_path / "corrupt"
    corrupt.write_bytes(b"unexpected response")
    result = fetch(tmp_path, corrupt, tmp_path / "missing")
    assert result.returncode != 0
    assert "SHA-256 mismatch" in result.stdout
    assert not (tmp_path / "header.h").exists()
    assert not (tmp_path / "header.h.part").exists()
