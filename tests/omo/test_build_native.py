"""Offline native build lifecycle. Never invoke the user's compiler in these unit tests."""
from __future__ import annotations

import subprocess
import sys
import sysconfig
from pathlib import Path

import pytest

from omo import _build_native as builder


def test_missing_compiler_fails_for_fresh_and_existing_installs(tmp_path, monkeypatch):
    monkeypatch.setattr(builder, "PACKAGE", tmp_path)
    monkeypatch.setattr(builder.shutil, "which", lambda *_: None)
    with pytest.raises(RuntimeError, match="compiler"):
        builder.build()
    kernel = tmp_path / ("_native" + sysconfig.get_config_var("EXT_SUFFIX"))
    kernel.write_bytes(b"previous")
    with pytest.raises(RuntimeError, match="compiler"):
        builder.build()
    assert kernel.read_bytes() == b"previous"


def test_matching_python_headers_are_required(tmp_path, monkeypatch):
    monkeypatch.setattr(builder.shutil, "which", lambda _: "c++")
    monkeypatch.setattr(sysconfig, "get_path", lambda _: str(tmp_path))
    with pytest.raises(RuntimeError, match="Python.h"):
        builder.build()


def test_managed_release_cannot_be_recompiled_in_place(tmp_path, monkeypatch):
    (tmp_path / "release.json").write_text("{}")
    monkeypatch.setattr(builder.sys, "prefix", str(tmp_path))
    monkeypatch.setattr(builder, "PACKAGE", tmp_path / "omo")
    with pytest.raises(RuntimeError, match="verified environment"):
        builder.build()


@pytest.mark.parametrize("failure", ["compiler", "load", None])
def test_only_a_loadable_candidate_replaces_the_previous_build(tmp_path, monkeypatch, failure):
    source = tmp_path / "native"
    source.mkdir()
    (tmp_path / "Python.h").touch()
    monkeypatch.setattr(builder, "PACKAGE", tmp_path)
    monkeypatch.setattr(builder.shutil, "which", lambda _: "/usr/bin/c++")
    monkeypatch.setattr(sysconfig, "get_path", lambda _: str(tmp_path))
    monkeypatch.setattr(sysconfig, "get_config_var", {"EXT_SUFFIX": ".test.so"}.get)
    monkeypatch.setattr(builder.sys, "platform", "linux")
    path = tmp_path / "_native.test.so"
    path.write_bytes(b"previous")
    commands = []

    def run(argv, *, check):
        assert check
        commands.append(argv)
        assert path.read_bytes() == b"previous"
        if len(commands) == 1:
            assert "-ffp-contract=off" in argv
            assert all(str(source / name) in argv for name in builder.SOURCES)
            Path(argv[-1]).write_bytes(b"candidate")
            if failure == "compiler":
                raise subprocess.CalledProcessError(1, argv)
        else:
            assert "-I" in argv and argv[-1] == str(Path(commands[0][-1]).parent)
            assert all(name in argv[-2] for name in ("Plan", "fill_observations", "decode_envelope", "pd_columns"))
            if failure == "load":
                raise subprocess.CalledProcessError(1, argv)

    monkeypatch.setattr(subprocess, "run", run)
    if failure:
        with pytest.raises(subprocess.CalledProcessError):
            builder.build()
        assert path.read_bytes() == b"previous"
    else:
        assert builder.build() == path
        assert path.read_bytes() == b"candidate"
    assert len(commands) == (1 if failure == "compiler" else 2)
    assert not Path(commands[0][-1]).parent.exists()


def test_compiler_rejection_fails_a_fresh_install(tmp_path, monkeypatch):
    (tmp_path / "Python.h").touch()
    monkeypatch.setattr(builder, "PACKAGE", tmp_path)
    monkeypatch.setattr(builder.shutil, "which", lambda _: "c++")
    monkeypatch.setattr(sysconfig, "get_path", lambda _: str(tmp_path))
    monkeypatch.setattr(sysconfig, "get_config_var", {"EXT_SUFFIX": ".test.so"}.get)
    monkeypatch.setattr(builder.sys, "platform", "linux")

    def reject(argv, **kwargs):
        raise subprocess.CalledProcessError(1, argv)

    monkeypatch.setattr(subprocess, "run", reject)
    with pytest.raises(subprocess.CalledProcessError):
        builder.build()
    assert not list(tmp_path.glob("*.so"))


def test_platform_wheel_build_stages_msvc_binary_outside_checkout(tmp_path, monkeypatch):
    (tmp_path / "Python.h").touch()
    out = tmp_path / "wheel"
    out.mkdir()
    monkeypatch.setattr(builder, "PACKAGE", tmp_path)
    monkeypatch.setattr(builder.shutil, "which", lambda name: name)
    monkeypatch.setattr(sysconfig, "get_path", lambda _: str(tmp_path))
    monkeypatch.setattr(sysconfig, "get_config_var", {"EXT_SUFFIX": ".test.pyd"}.get)
    monkeypatch.setattr(sys, "platform", "win32")

    def run(argv, *, check, cwd=None):
        assert check
        if cwd is None:
            assert "-I" in argv and Path(argv[-1]).parent == out
        else:
            assert argv[0] == "cl.exe" and "/std:c++17" in argv
            assert argv[-1].startswith("/OUT:")
            candidate = Path(argv[-1][len("/OUT:"):])
            assert candidate.parent == Path(cwd)
            candidate.write_bytes(b"msvc")

    monkeypatch.setattr(subprocess, "run", run)
    assert builder.build(output_dir=out) == out / "_native.test.pyd"
    assert (out / "_native.test.pyd").read_bytes() == b"msvc"
    assert not list(tmp_path.glob("*.pyd"))


def test_missing_kernel_blocks_runtime_but_preserves_build_entrypoint():
    # Hide just the compiled module in a child, never alter the developer's build.
    import botlab

    script = """
import sys
sys.path[:0] = sys.argv[1:]
sys.modules["omo._native"] = None
from omo import _build_native
from omo._cli import main
sys.exit(main(["sim", "unused"]))
"""
    roots = [str(Path(module.__file__).resolve().parents[1]) for module in (builder, botlab)]
    result = subprocess.run([sys.executable, "-I", "-c", script, *roots], capture_output=True, text=True)
    assert result.returncode == 1
    assert "Missing required OMO C++ kernel (omo._native)" in result.stderr
    assert "Traceback" not in result.stderr
