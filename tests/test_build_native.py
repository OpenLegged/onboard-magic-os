"""Offline native build lifecycle. Never invoke the user's compiler in these unit tests."""
from __future__ import annotations

import subprocess
import sysconfig
from pathlib import Path

import pytest

from omo import _build_native as builder


def test_missing_compiler_is_explicit_and_keeps_portable_wheel_usable(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(builder, "PACKAGE", tmp_path)
    monkeypatch.setattr(builder.shutil, "which", lambda *_: None)
    assert builder.build(optional=True) is None
    assert "Using the Python runtime" in capsys.readouterr().err
    with pytest.raises(RuntimeError, match="compiler"):
        builder.build()
    (tmp_path / ("_native" + sysconfig.get_config_var("EXT_SUFFIX"))).touch()
    with pytest.raises(RuntimeError, match="compiler"):
        builder.build(optional=True)


def test_managed_release_cannot_be_recompiled_in_place(tmp_path, monkeypatch):
    (tmp_path / "release.json").write_text("{}")
    monkeypatch.setattr(builder.sys, "prefix", str(tmp_path))
    monkeypatch.setattr(builder, "PACKAGE", tmp_path / "omo")
    with pytest.raises(RuntimeError, match="verified environment"):
        builder.build(optional=True)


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


def test_missing_float_charconv_in_system_compiler_keeps_a_fresh_install_portable(tmp_path, monkeypatch, capsys):
    (tmp_path / "Python.h").touch()
    monkeypatch.setattr(builder, "PACKAGE", tmp_path)
    monkeypatch.setattr(builder.shutil, "which", lambda _: "c++")
    monkeypatch.setattr(sysconfig, "get_path", lambda _: str(tmp_path))
    monkeypatch.setattr(sysconfig, "get_config_var", {"EXT_SUFFIX": ".test.so"}.get)
    monkeypatch.setattr(builder.sys, "platform", "linux")

    def reject(argv, **kwargs):
        raise subprocess.CalledProcessError(1, argv)

    monkeypatch.setattr(subprocess, "run", reject)
    assert builder.build(optional=True) is None
    assert "compilation failed" in capsys.readouterr().err
    assert not list(tmp_path.glob("*.so"))
