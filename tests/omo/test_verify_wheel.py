"""The candidate gate must reject incomplete wheels before installing them."""

from __future__ import annotations

import re
import runpy
import zipfile
from pathlib import Path

import pytest

from omo._pin import BOTLAB_COMMIT, BOTLAB_TAG, REQUIREMENT

VERIFY = runpy.run_path(str(Path(__file__).resolve().parents[2] / "scripts/verify_wheel.py"))


def _wheel(tmp_path: Path, *, missing_doc: bool = False, missing_omo: bool = False,
           omit: str | None = None) -> Path:
    wheel = tmp_path / "candidate-1-py3-none-any.whl"
    names = [
        "omo/acceleration/__init__.py", "omo/acceleration/cli.py", "omo/acceleration/runtime.py",
        "omo/acceleration/gpu.py", "omo/acceleration/hardware.py", "omo/acceleration/ort_ep.py",
        "omo/acceleration/bundled.py", "omo/acceleration/huixi_ref.py", "omo/acceleration/huixi.py",
        "omo/acceleration/auto.py", "omo/acceleration/prepare.py", "omo/acceleration/compilers.py", "omo/acceleration/bpu.py",
        "omo/acceleration/rknn.py", "omo/gateway.py", "omo/board_channel.py", "omo/network.py",
        "omo/__init__.py", "omo/_cli.py", "omo/__main__.py",
        "omo/_version.py", "omo/_pin.py",
        "omo/host.py", "omo/local.py", "omo/manage.py", "omo/ros/serve.py", "omo/web_sim.py",
        "omo/hil/__init__.py", "omo/hil/agent.py", "omo/hil/gateway.py", "omo/hil/store.py",
        "omo/sim/limits.py",
        "omo/_build_ros.py",
        "omo/_clock.py",
        "omo/native/python_compat.hpp", "omo/native/joint_command.hpp", "omo/native/ros_joint_command.hpp",
        "omo/native/ros.cpp", "omo/native/ros_dds_gid.hpp", "omo/native/ros_typesupport.hpp", "omo/native/ros_fields.hpp", "omo/ros/native.py",
        "omo/ros/ros1.py", "omo/ros/ros1_graph.py", "omo/ros/ros1_fields.py",
        "omo/_build_ros1.py", "omo/ros/ros1_native.py", "omo/native/ros1.cpp",
        "omo/native/ros1_fields.hpp", "omo/native/ros_mapping.hpp", "omo/native/ros_reader.hpp",
        "omo/native/ros2_values.hpp", "omo/native/ros_stream_api.hpp",
        "omo/native/ros_methods.inc", "omo/native/ros_module.hpp",
        "omo/native/periodic.hpp", "omo/native/ros_stream.hpp", "omo/native/ros_command_header.hpp",
        "omo/native/ros_feedback.hpp", "omo/real/stream.py", "omo/real/step_wire.py",
        "omo/native/ros_mapped_feedback.hpp", "omo/native/ros_output_plan.hpp",
        "omo/real/mapped_inputs.py", "omo/real/mapped_outputs.py",
    ]
    if missing_omo:
        names = [name for name in names if not name.startswith("omo/")]
    names.extend(f"omo/docs/{name}" for name in VERIFY["DOCS"])
    if missing_doc:
        names.remove("omo/docs/error-guide.md")
    if omit:
        names.remove(omit)
    with zipfile.ZipFile(wheel, "w") as archive:
        for name in names:
            archive.writestr(name, "fixture")
        archive.writestr(
            "onboard_magic_os-0.1.0.dist-info/METADATA",
            "Metadata-Version: 2.1\n"
            "Name: onboard-magic-os\n"
            "Version: 0.1.0\n"
            f"Requires-Dist: {REQUIREMENT}\n",
        )
        archive.writestr(
            "onboard_magic_os-0.1.0.dist-info/entry_points.txt",
            "[console_scripts]\nomo = omo._cli:main\n",
        )
    return wheel


def test_gate_requires_bundled_docs(tmp_path):
    with pytest.raises(ValueError, match="error-guide.md"):
        VERIFY["verify_archive"](_wheel(tmp_path, missing_doc=True))


def test_gate_requires_omo_runtime_as_well_as_the_dependency(tmp_path):
    with pytest.raises(ValueError, match="omo/host.py"):
        VERIFY["verify_archive"](_wheel(tmp_path, missing_omo=True))


@pytest.mark.parametrize("name", [
    "omo/gateway.py", "omo/board_channel.py", "omo/network.py", "omo/acceleration/__init__.py", "omo/acceleration/cli.py",
    "omo/acceleration/runtime.py", "omo/acceleration/auto.py", "omo/acceleration/prepare.py", "omo/acceleration/compilers.py",
    "omo/acceleration/gpu.py", "omo/acceleration/hardware.py", "omo/acceleration/ort_ep.py",
    "omo/acceleration/bundled.py", "omo/acceleration/huixi_ref.py", "omo/acceleration/huixi.py",
    "omo/acceleration/bpu.py", "omo/acceleration/rknn.py",
])
def test_gate_requires_the_omo_controller_gateway(tmp_path, name):
    with pytest.raises(ValueError, match=name):
        VERIFY["verify_archive"](_wheel(tmp_path, omit=name))


@pytest.mark.parametrize("module", ["agent", "backends", "devices", "host", "service", "targets", "worker"])
def test_gate_rejects_the_standalone_model_service(tmp_path, module):
    wheel = _wheel(tmp_path)
    with zipfile.ZipFile(wheel, "a") as archive:
        archive.writestr(f"botlab/hil/{module}.py", "fixture")
    with pytest.raises(ValueError, match=f"botlab/hil/{module}.py"):
        VERIFY["verify_archive"](wheel)


@pytest.mark.parametrize("name", [
    "omo/_pin.py",
    "omo/hil/agent.py", "omo/hil/gateway.py", "omo/hil/store.py", "omo/sim/limits.py",
    "omo/_build_ros.py",
    "omo/_clock.py",
    "omo/native/python_compat.hpp", "omo/native/joint_command.hpp", "omo/native/ros_joint_command.hpp",
    "omo/native/ros.cpp", "omo/native/ros_dds_gid.hpp", "omo/native/ros_typesupport.hpp", "omo/native/ros_fields.hpp", "omo/ros/native.py",
    "omo/ros/ros1.py", "omo/ros/ros1_graph.py", "omo/ros/ros1_fields.py",
    "omo/_build_ros1.py", "omo/ros/ros1_native.py", "omo/native/ros1.cpp",
    "omo/native/ros1_fields.hpp", "omo/native/ros_mapping.hpp", "omo/native/ros_reader.hpp",
    "omo/native/ros2_values.hpp", "omo/native/ros_stream_api.hpp",
    "omo/native/ros_methods.inc", "omo/native/ros_module.hpp",
    "omo/native/periodic.hpp", "omo/native/ros_stream.hpp", "omo/native/ros_command_header.hpp",
    "omo/native/ros_feedback.hpp", "omo/real/stream.py", "omo/real/step_wire.py",
    "omo/native/ros_mapped_feedback.hpp", "omo/native/ros_output_plan.hpp",
    "omo/real/mapped_inputs.py", "omo/real/mapped_outputs.py",
])
def test_gate_requires_the_ros_native_sources(tmp_path, name):
    with pytest.raises(ValueError, match=name):
        VERIFY["verify_archive"](_wheel(tmp_path, omit=name))


def test_gate_refuses_a_ui_snapshot_in_the_wheel(tmp_path):
    wheel = _wheel(tmp_path)
    with zipfile.ZipFile(wheel, "a") as archive:
        archive.writestr("omo/ui/index.html", "<html></html>")
    with pytest.raises(ValueError, match="ships no UI snapshot"):
        VERIFY["verify_archive"](wheel)


def test_gate_refuses_a_bundled_botlab_package(tmp_path):
    wheel = _wheel(tmp_path)
    with zipfile.ZipFile(wheel, "a") as archive:
        archive.writestr("botlab/__init__.py", "")
    with pytest.raises(ValueError, match="must not bundle botlab/"):
        VERIFY["verify_archive"](wheel)


def test_gate_requires_the_pinned_botlab_dependency(tmp_path):
    wheel = _wheel(tmp_path)
    with zipfile.ZipFile(wheel) as archive:
        entries = {name: archive.read(name) for name in archive.namelist()}
    entries["onboard_magic_os-0.1.0.dist-info/METADATA"] = (
        b"Metadata-Version: 2.1\nName: onboard-magic-os\nVersion: 0.1.0\n"
        b"Requires-Dist: botlab-python>=0.4.1\n"
    )
    with zipfile.ZipFile(wheel, "w") as archive:
        for name, content in entries.items():
            archive.writestr(name, content)
    with pytest.raises(ValueError, match="pinned botlab-python"):
        VERIFY["verify_archive"](wheel)


def test_gate_requires_console_scripts_only_from_omo(tmp_path):
    wheel = _wheel(tmp_path)
    with zipfile.ZipFile(wheel) as archive:
        entries = {name: archive.read(name) for name in archive.namelist()}
    entries["onboard_magic_os-0.1.0.dist-info/entry_points.txt"] = (
        b"[console_scripts]\nomo = omo._cli:main\nbotlab = botlab._cli:main\n"
    )
    with zipfile.ZipFile(wheel, "w") as archive:
        for name, content in entries.items():
            archive.writestr(name, content)
    with pytest.raises(ValueError, match="console scripts"):
        VERIFY["verify_archive"](wheel)


def test_candidate_acceptance_needs_the_browser_runtime(tmp_path):
    with pytest.raises(SystemExit) as error:
        VERIFY["main"]([str(_wheel(tmp_path)), "--out", str(tmp_path / "acceptance")])
    assert error.value.code == 2


def test_existing_output_environment_is_protected(tmp_path):
    out = tmp_path / "existing"
    out.mkdir()
    marker = out / "keep"
    marker.write_text("existing environment")
    with pytest.raises(SystemExit) as error:
        VERIFY["main"]([str(_wheel(tmp_path)), "--source-wheel", "--out", str(out)])
    assert error.value.code == 2
    assert marker.read_text() == "existing environment"


@pytest.mark.parametrize("name", ["omo/assets/ort.wasm", "omo/runtime/mujoco.wasm.br", "omo/ui/pyodide.wasm.gz"])
def test_core_wheel_rejects_bundled_wasm(tmp_path, name):
    wheel = _wheel(tmp_path)
    with zipfile.ZipFile(wheel, "a") as archive:
        archive.writestr(name, b"\x00asm")
    with pytest.raises(ValueError, match="must not contain WASM"):
        VERIFY["verify_archive"](wheel)


def test_core_wheel_without_wasm_passes(tmp_path):
    assert VERIFY["verify_archive"](_wheel(tmp_path)) is None


def test_wheel_must_be_portable(tmp_path):
    wheel = _wheel(tmp_path).rename(tmp_path / "candidate-1-cp313-cp313-linux_x86_64.whl")
    with pytest.raises(ValueError, match="must be portable"):
        VERIFY["verify_archive"](wheel)


def test_portable_wheel_must_not_ship_a_build_computer_binary(tmp_path):
    wheel = _wheel(tmp_path)
    with zipfile.ZipFile(wheel, "a") as archive:
        archive.writestr("omo/_native.cpython-312-darwin.so", "binary")
    with pytest.raises(ValueError, match="host binaries"):
        VERIFY["verify_archive"](wheel)


# -- pinned botlab-python revision ------------------------------------------


ROOT = Path(__file__).resolve().parents[2]


def test_pyproject_names_the_pinned_tag():
    assert f'"{REQUIREMENT}"' in (ROOT / "pyproject.toml").read_text(encoding="utf-8")


def test_lock_holds_the_commit_the_tag_named():
    lock = (ROOT / "uv.lock").read_text(encoding="utf-8")
    source = re.search(r"botlab-python\?rev=([^#\"]+)#([0-9a-f]{40})", lock)
    assert source and source.groups() == (BOTLAB_TAG, BOTLAB_COMMIT), source


@pytest.mark.parametrize("asset", [
    "omo_huixi_r1/__init__.py", "omo/acceleration/omo-r1-engine", "omo/driver/model.ref",
    "omo/lib/librhinort.so.1", "omo/lib/libHxil.so.2", "omo/sdk/rhino_api.h",
    "omo/omo_huixi_r1-0.1.0-py3-none-linux_aarch64.whl",
])
def test_huixi_plugin_and_system_assets_stay_out_of_omo(tmp_path, asset):
    wheel = _wheel(tmp_path)
    with zipfile.ZipFile(wheel, "a") as archive:
        archive.writestr(asset, b"fixture")
    with pytest.raises(ValueError, match="Huixi"):
        VERIFY["verify_archive"](wheel)
