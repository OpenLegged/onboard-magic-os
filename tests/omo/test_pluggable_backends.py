"""Unit tests for pluggable inference backends and the 7 edge accelerator targets."""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
import tarfile
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from omo import manage
from omo import upgrade as upgrade_module
from omo.acceleration import auto, bpu, hardware, huixi, ort_ep, rknn, runtime
from omo.manage import Refused
from omo.upgrade import Upgrade
from scripts import build_plugin_catalog, install_board


@pytest.fixture(autouse=True)
def clean_environment(monkeypatch):
    for key in ("OMO_ACCELERATORS", "OMO_ORT_PROVIDER", "OMO_ORT_THREADS"):
        monkeypatch.delenv(key, raising=False)


# -- hardware detection -------------------------------------------------------


@pytest.fixture
def hw(tmp_path, monkeypatch):
    """Isolated sysfs/device-tree files and deterministic module/package probes."""
    paths = SimpleNamespace(
        root=tmp_path,
        compat=tmp_path / "compatible",
        model=tmp_path / "model",
        board_info=tmp_path / "boardinfo",
        soc_info_name=tmp_path / "socinfo_name",
        dmi=tmp_path / "product_name",
        cpuinfo=tmp_path / "cpuinfo",
        npu=tmp_path / "npu",
        nv_tegra=tmp_path / "nv_tegra_release",
        nvidia_dev=tmp_path / "nvidia0",
        ascend_dev=tmp_path / "davinci0",
        ascend_dir=tmp_path / "Ascend",
        huixi_dev=tmp_path / "huixi0",
        huixi_dir=tmp_path / "huixi",
    )
    paths.compat.write_bytes(b"")
    paths.model.write_bytes(b"")
    paths.board_info.mkdir()
    paths.dmi.write_bytes(b"")
    paths.cpuinfo.write_bytes(b"")
    for name, path in {
        "DEVICE_TREE_COMPATIBLE": paths.compat,
        "DEVICE_TREE_MODEL": paths.model,
        "BOARD_INFO": paths.board_info,
        "SOC_INFO_NAME": paths.soc_info_name,
        "DMI_PRODUCT_NAME": paths.dmi,
        "CPUINFO": paths.cpuinfo,
        "NV_TEGRA_RELEASE": paths.nv_tegra,
        "NVIDIA_DEVICE": paths.nvidia_dev,
        "ASCEND_DEVICE": paths.ascend_dev,
        "ASCEND_DIR": paths.ascend_dir,
        "HUIXI_DEVICE": paths.huixi_dev,
        "HUIXI_DIR": paths.huixi_dir,
    }.items():
        monkeypatch.setattr(hardware, name, path)
    monkeypatch.setattr(auto, "DEVICE_TREE", paths.compat)
    monkeypatch.setattr(hardware, "npu_home", lambda: paths.npu)
    monkeypatch.setattr(hardware, "_has_module", lambda name: False)
    monkeypatch.setattr(hardware, "_package_version", lambda *names: None)
    monkeypatch.setattr(hardware, "_has_entry_point", lambda name, group=hardware.BACKEND_ENTRY_POINT_GROUP: False)
    monkeypatch.setattr(hardware, "_ort_providers", lambda: ())
    def detect(**overrides):
        kwargs = {"compatible_path": paths.compat, "npu_dir": paths.npu, "ort_providers": ()}
        kwargs.update(overrides)
        return hardware.detect_accelerators(**kwargs)

    paths.detect = detect
    return paths


def test_rknn_detection_requires_rockchip_aarch64_and_supported_python(hw):
    hw.compat.write_bytes(b"rockchip,rk3588-board\0rockchip,rk3588\0")
    hw.npu.mkdir()
    (hw.npu / "version").write_text("rknn 2.5.0 python 3.10", encoding="ascii")
    found = hw.detect(machine="aarch64", python_version=(3, 10))
    assert found == [{
        "id": "rknn",
        "label": "Rockchip RKNN (RK3588)",
        "installed": True,
        "online_install": True,
        "version": "rknn 2.5.0 python 3.10",
    }]
    # Python 3.13 and non-aarch64 hosts do not get the Rockchip wheel/toolchain.
    assert hw.detect(machine="aarch64", python_version=(3, 13)) == []
    assert hw.detect(machine="x86_64", python_version=(3, 10)) == []
    hw.compat.write_bytes(b"rockchip,rk3399\0")
    assert hw.detect(machine="aarch64", python_version=(3, 10)) == []


def test_rknn_installed_by_module_or_entry_point_without_version_file(hw, monkeypatch):
    hw.compat.write_bytes(b"rockchip,rk3576\0")
    monkeypatch.setattr(hardware, "_has_module", lambda name: name == "rknnlite")
    found = hw.detect(machine="aarch64", python_version=(3, 12))
    assert len(found) == 1
    assert found[0]["label"] == "Rockchip RKNN (RK3576)"
    assert found[0]["installed"] is True
    assert "version" not in found[0]
    monkeypatch.setattr(hardware, "_has_module", lambda name: False)
    monkeypatch.setattr(hardware, "_has_entry_point", lambda name, group=None: name == "rknn")
    assert hw.detect(machine="aarch64", python_version=(3, 12))[0]["installed"] is True


@pytest.mark.parametrize("compat", [
    b"d-robotics,rdk-x5\0",
    b"horizon,rdk-s100\0",
    b"hobot,rdk-x3\0",
])
def test_bpu_detection_for_drobotics_horizon_and_hobot_compatible(hw, monkeypatch, compat):
    hw.compat.write_bytes(compat)
    monkeypatch.setattr(hardware, "_has_module", lambda name: name == "hbm_runtime")
    monkeypatch.setattr(hardware, "_package_version", lambda *names: "2.4.0" if "hbm_runtime" in names else None)
    found = hw.detect(machine="aarch64", python_version=(3, 10))
    assert found == [{
        "id": "bpu",
        "label": "D-Robotics RDK BPU",
        "installed": True,
        "online_install": False,
        "version": "2.4.0",
    }]


@pytest.mark.parametrize("soc,legacy,model,expected", [
    (" X5\n", None, "", "rdk-x5"),
    ("S100", None, "", "rdk-s100"),
    (None, "X5M", "", "rdk-x5"),
    (None, "X5H", "", "rdk-x5"),
    ("(null)", "X5U", "", "rdk-x5"),
    (None, None, "D-Robotics RDK X5 V0.1", "rdk-x5"),
    (None, None, "D-Robotics RDK X5 V1.0", "rdk-x5"),
    ("(null)", "", "D-Robotics RDK S100 V1P1", "rdk-s100"),
])
def test_rdk_target_without_compatible(hw, soc, legacy, model, expected):
    hw.compat.unlink()
    if soc is not None:
        (hw.board_info / "soc_name").write_text(soc, encoding="ascii")
    if legacy is not None:
        hw.soc_info_name.write_text(legacy + "\n", encoding="ascii")
    hw.model.write_bytes(model.encode("ascii") + b"\0")
    assert hardware.rdk_target("") == expected
    assert auto.target() == ("bpu", "bpu")


@pytest.mark.parametrize("soc,legacy", [("unknown", "X5H"), ("X3", None), (None, "X5U-unknown")])
def test_rdk_unknown_sysfs_identity_blocks_device_tree_fallback(hw, soc, legacy):
    if soc:
        (hw.board_info / "soc_name").write_text(soc, encoding="ascii")
    if legacy:
        hw.soc_info_name.write_text(legacy, encoding="ascii")
    hw.model.write_bytes(b"D-Robotics RDK X5 V1.0\0")
    assert hardware.rdk_target("hobot,x5\0") is None


@pytest.mark.parametrize("compatible,expected", [
    ("vendor,board\0d-robotics,rdk-x5\0", "rdk-x5"),
    ("Horizon,rdk_s100\0hobot,s100", "rdk-s100"),
    ("hobot,rdk-x3\0", None),
    ("d-robotics,rdk-s100-extra\0", None),
    ("hobot,x5\0horizon,s100\0", None),
])
def test_rdk_legacy_compatible_requires_one_exact_target(hw, compatible, expected):
    hw.compat.write_bytes(compatible.encode("ascii"))
    assert hardware.rdk_target(compatible) == expected
    # Vendor recognition still permits the existing administrator-managed BPU path.
    assert auto.target() == ("bpu", "bpu")


def test_rdk_unknown_board_and_conflicting_device_tree_are_not_targets(hw):
    assert hardware.rdk_target("") is None
    assert auto.target() is None
    assert hardware.rdk_target("other-hobot,x5\0") is None
    hw.model.write_bytes(b"D-Robotics RDK X5 V1.0\0")
    assert hardware.rdk_target("d-robotics,rdk-s100\0") is None


@pytest.mark.parametrize("soc,variant,model,tag", [
    ("S100P", "", "", ""),
    ("S100", "RDK S100P", "", ""),
    ("S100", "s100p", "", ""),
    ("S100", "", "D-Robotics RDK S100P V1P1", ""),
    ("S100", "", "", "hobot,rdk_s100p"),
    ("S600", "", "", ""),
])
def test_rdk_other_s_series_never_selects_s100_artifact(hw, soc, variant, model, tag):
    (hw.board_info / "soc_name").write_text(soc, encoding="ascii")
    (hw.board_info / "board_type").write_text(variant, encoding="ascii")
    hw.model.write_bytes(model.encode("ascii") + b"\0")
    assert hardware.rdk_target(f"d-robotics,rdk-s100\0{tag}\0") is None


@pytest.mark.parametrize("source", ["compatible", "tegra_release", "nvidia_device"])
def test_tensorrt_detection_sources_and_ort_provider(hw, source):
    if source == "compatible":
        hw.compat.write_bytes(b"nvidia,tegra234\0")
    elif source == "tegra_release":
        hw.nv_tegra.write_text("# R35 (release), REVISION: 4.1\n", encoding="ascii")
    else:
        hw.nvidia_dev.write_text("", encoding="ascii")
    found = hardware.detect_accelerators(
        compatible_path=hw.compat, machine="aarch64", python_version=(3, 10),
        ort_providers={"TensorrtExecutionProvider"}, npu_dir=hw.npu,
    )
    assert found == [{
        "id": "tensorrt",
        "label": "NVIDIA TensorRT",
        "installed": True,
        "online_install": True,
    }]


def test_openvino_requires_x86_64_genuine_intel_and_reports_provider_or_module(hw, monkeypatch):
    hw.cpuinfo.write_text("vendor_id\t: GenuineIntel\nmodel name\t: Test CPU\n", encoding="ascii")
    monkeypatch.setattr(hardware, "_package_version", lambda *names: "2024.4" if "openvino" in names else None)
    found = hw.detect(machine="x86_64", python_version=(3, 12), ort_providers={"OpenVINOExecutionProvider"})
    assert found == [{
        "id": "openvino",
        "label": "Intel OpenVINO",
        "installed": True,
        "online_install": True,
        "version": "2024.4",
    }]
    assert hw.detect(machine="aarch64", python_version=(3, 12), ort_providers={"OpenVINOExecutionProvider"}) == []
    hw.cpuinfo.write_text("vendor_id\t: AuthenticAMD\n", encoding="ascii")
    assert hw.detect(machine="x86_64", python_version=(3, 12), ort_providers={"OpenVINOExecutionProvider"}) == []


def test_qnn_detection_reports_qnn_provider_or_entry_point_version(hw, monkeypatch):
    hw.compat.write_bytes(b"qcom,qcs8550\0")
    monkeypatch.setattr(hardware, "_package_version", lambda *names: "1.22.0" if "onnxruntime-qnn" in names else None)
    found = hw.detect(machine="aarch64", python_version=(3, 10), ort_providers={"QNNExecutionProvider"})
    assert found == [{
        "id": "qnn",
        "label": "Qualcomm QNN",
        "installed": True,
        "online_install": True,
        "version": "1.22.0",
    }]
    monkeypatch.setattr(hardware, "_has_entry_point", lambda name, group=None: name == "qnn")
    assert hw.detect(machine="aarch64", python_version=(3, 10))[0]["installed"] is True


@pytest.mark.parametrize("source", ["device", "dir", "compatible"])
def test_cann_detection_sources(hw, monkeypatch, source):
    if source == "device":
        hw.ascend_dev.write_text("", encoding="ascii")
    elif source == "dir":
        hw.ascend_dir.mkdir()
    else:
        hw.compat.write_bytes(b"hisilicon,ascend910\0")
    monkeypatch.setattr(hardware, "_has_module", lambda name: name == "acl")
    found = hw.detect(machine="aarch64", python_version=(3, 10))
    assert found == [{
        "id": "cann",
        "label": "Huawei Ascend CANN",
        "installed": True,
        "online_install": False,
    }]


@pytest.mark.parametrize("source", ["compatible", "device", "dir"])
def test_huixi_detection_sources_and_entry_point(hw, monkeypatch, source):
    if source == "compatible":
        hw.compat.write_bytes(b"huixi,npu-v1\0")
    elif source == "device":
        hw.huixi_dev.write_text("", encoding="ascii")
    else:
        hw.huixi_dir.mkdir()
    monkeypatch.setattr(hardware, "_has_entry_point", lambda name, group=None: name == "huixi")
    found = hw.detect(machine="aarch64", python_version=(3, 10))
    assert found == [{
        "id": "huixi",
        "label": "Huixi NPU",
        "installed": True,
        "online_install": False,
    }]


def test_no_accelerator_on_unrecognised_host(hw):
    assert hw.detect(machine="x86_64", python_version=(3, 12)) == []


def test_detect_board_name_prefers_device_tree_model_then_dmi_then_accelerator_label(hw, monkeypatch):
    hw.model.write_bytes(b"Radxa\x00Rock 5B\x00")
    hw.dmi.write_text("Some DMI Name\n", encoding="ascii")
    assert hardware.detect_board_name(model_path=hw.model, dmi_path=hw.dmi) == "Radxa Rock 5B"

    hw.model.write_bytes(b"")
    assert hardware.detect_board_name(model_path=hw.model, dmi_path=hw.dmi) == "Some DMI Name"

    for generic in ("", "Default string", "System Product Name", "To be filled by O.E.M.", "Unknown"):
        hw.dmi.write_text(generic, encoding="ascii")
        hw.compat.write_bytes(b"rockchip,rk3588\0")
        assert hardware.detect_board_name(
            compatible_path=hw.compat, model_path=hw.model, dmi_path=hw.dmi,
            machine="aarch64", python_version=(3, 10),
        ) == "Rockchip RKNN (RK3588)"
    hw.compat.write_bytes(b"")
    assert hardware.detect_board_name(
        compatible_path=hw.compat, model_path=hw.model, dmi_path=hw.dmi,
        machine="x86_64", python_version=(3, 12),
    ) is None


def test_detect_board_name_fallback_never_probes_ort(hw, monkeypatch):
    hw.compat.write_bytes(b"nvidia,tegra234\0")
    monkeypatch.setattr(hardware, "_ort_providers", lambda: pytest.fail("probed ORT while naming board"))
    assert hardware.detect_board_name(
        compatible_path=hw.compat, model_path=hw.model, dmi_path=hw.dmi,
        machine="aarch64", python_version=(3, 10),
    ) == "NVIDIA TensorRT"


# -- upgrade capability and package NPU checks --------------------------------


@pytest.fixture
def upgrade_rig(tmp_path):
    root = tmp_path / "runtime"
    root.mkdir()
    upgrade = Upgrade(root)
    package = root / "upgrade" / "package"
    package.mkdir(parents=True)
    (package / "board_services.py").write_text('NPU_ARCHIVE = "npu.tar.gz"\n', encoding="utf-8")
    return SimpleNamespace(upgrade=upgrade, root=root, package=package)


def npu_descriptor(accelerator=None):
    info = {"version": "rknn 2.5.0 python 3.10", "sha256": "a" * 64, "tree_sha256": "b" * 64}
    if accelerator is not None:
        info["accelerator"] = accelerator
    return info


def test_capability_reports_board_and_all_detected_accelerators(upgrade_rig, monkeypatch):
    seen = []

    def detect_accelerators(**kwargs):
        seen.append(kwargs)
        return [
            {"id": "tensorrt", "label": "NVIDIA TensorRT", "installed": True, "online_install": True},
            {"id": "openvino", "label": "Intel OpenVINO", "installed": False, "online_install": True},
        ]

    monkeypatch.setattr(upgrade_module, "detect_accelerators", detect_accelerators)
    monkeypatch.setattr(upgrade_module, "detect_board_name", lambda **kwargs: "Jetson Orin")
    monkeypatch.setattr(upgrade_module, "platform", SimpleNamespace(machine=lambda: "aarch64"))
    monkeypatch.setattr(upgrade_module, "sys", SimpleNamespace(version_info=(3, 10, 12)))
    monkeypatch.setattr(upgrade_module, "_libc", lambda: "glibc 2.35")
    capability = upgrade_rig.upgrade.capability()
    assert capability == {
        "version": 1,
        "machine": "aarch64",
        "python": [3, 10, 12],
        "libc": "glibc 2.35",
        "board": "Jetson Orin",
        "accelerator": "tensorrt",
        "accelerators": [
            {"id": "tensorrt", "label": "NVIDIA TensorRT", "installed": True, "online_install": True},
            {"id": "openvino", "label": "Intel OpenVINO", "installed": False, "online_install": True},
        ],
    }
    assert seen and seen[0]["machine"] == "aarch64" and tuple(seen[0]["python_version"]) == (3, 10, 12)


def test_capability_omits_board_and_accelerator_fields_on_plain_cpu(upgrade_rig, monkeypatch):
    monkeypatch.setattr(upgrade_module, "detect_accelerators", lambda **kwargs: [])
    monkeypatch.setattr(upgrade_module, "detect_board_name", lambda **kwargs: None)
    monkeypatch.setattr(upgrade_module, "platform", SimpleNamespace(machine=lambda: "x86_64"))
    monkeypatch.setattr(upgrade_module, "sys", SimpleNamespace(version_info=(3, 12, 3)))
    monkeypatch.setattr(upgrade_module, "_libc", lambda: None)
    capability = upgrade_rig.upgrade.capability()
    assert capability == {
        "version": 1,
        "machine": "x86_64",
        "python": [3, 12, 3],
        "libc": None,
    }
    assert "board" not in capability and "accelerator" not in capability and "accelerators" not in capability


def test_primary_accelerator_uses_first_detected_or_legacy_rockchip_fallback(monkeypatch):
    monkeypatch.setattr(upgrade_module, "_accelerators", lambda: [{"id": "qnn"}, {"id": "openvino"}])
    assert upgrade_module._accelerator() == "qnn"

    monkeypatch.setattr(upgrade_module, "_accelerators", lambda: [])
    monkeypatch.setattr(upgrade_module, "target", lambda: ("rknn", "rk3588"))
    monkeypatch.setattr(upgrade_module, "platform", SimpleNamespace(machine=lambda: "aarch64"))
    monkeypatch.setattr(upgrade_module, "sys", SimpleNamespace(version_info=(3, 10, 12)))
    assert upgrade_module._accelerator() == "rknn"

    assert upgrade_module._accelerator() == "rknn"
    monkeypatch.setattr(upgrade_module, "platform", SimpleNamespace(machine=lambda: "x86_64"))
    assert upgrade_module._accelerator() is None
    monkeypatch.setattr(upgrade_module, "platform", SimpleNamespace(machine=lambda: "aarch64"))
    monkeypatch.setattr(upgrade_module, "sys", SimpleNamespace(version_info=(3, 13, 0)))
    assert upgrade_module._accelerator() is None
    monkeypatch.setattr(upgrade_module, "sys", SimpleNamespace(version_info=(3, 10, 12)))
    monkeypatch.setattr(upgrade_module, "target", lambda: ("bpu", "bpu"))
    assert upgrade_module._accelerator() is None
    monkeypatch.setattr(upgrade_module, "target", lambda: None)
    assert upgrade_module._accelerator() is None


def test_check_npu_validates_description_id_installer_and_board(upgrade_rig, monkeypatch):
    files = [upgrade_module.NPU_ARCHIVE]
    upgrade = upgrade_rig.upgrade

    def manifest_for(info):
        return {"format": upgrade_module.NPU_FORMAT, "npu": info}

    def raw_check(info, candidate=files):
        return upgrade._check_npu(manifest_for(info), candidate)

    monkeypatch.setattr(upgrade_module, "_accelerators", lambda: [{"id": "tensorrt"}])
    raw_check(npu_descriptor("tensorrt"))
    # A missing accelerator id is an older RKNN package, not an error by itself.
    monkeypatch.setattr(upgrade_module, "_accelerators", lambda: [{"id": "rknn"}])
    raw_check(npu_descriptor())

    for bad in (
        None,
        [],
        {"version": "", "sha256": "a" * 64, "tree_sha256": "b" * 64},
        {"version": "v1", "sha256": "A" * 64, "tree_sha256": "b" * 64},
        {"version": "v1", "sha256": "a" * 64},
        {"version": "v1", "tree_sha256": "b" * 64},
    ):
        with pytest.raises(Refused, match="its NPU tools are not described"):
            raw_check(bad)
    with pytest.raises(Refused, match="its NPU tools are not described"):
        raw_check(npu_descriptor("tensorrt"), candidate=[])

    monkeypatch.setattr(upgrade_module, "_accelerators", lambda: [{"id": "rknn"}])
    for bad_id in ("Bad ID", "", 7, "a" * 33):
        with pytest.raises(Refused, match="accelerator id is invalid"):
            raw_check(npu_descriptor(bad_id))

    (upgrade_rig.package / "board_services.py").write_text("import sys\n", encoding="utf-8")
    with pytest.raises(Refused, match="its own installer cannot install"):
        raw_check(npu_descriptor("rknn"))
    (upgrade_rig.package / "board_services.py").write_text(
        'NPU_ARCHIVE = "npu.tar.gz"\n', encoding="utf-8"
    )

    monkeypatch.setattr(upgrade_module, "_accelerators", lambda: [])
    with pytest.raises(Refused, match="no Rockchip NPU"):
        raw_check(npu_descriptor())
    monkeypatch.setattr(upgrade_module, "_accelerators", lambda: [{"id": "rknn"}])
    with pytest.raises(Refused, match="does not report tensorrt"):
        raw_check(npu_descriptor("tensorrt"))
    monkeypatch.setattr(upgrade_module, "_accelerators", lambda: [{"id": "tensorrt"}])
    raw_check(npu_descriptor("tensorrt"))


# -- runtime backend discovery, factory resolution and sessions ---------------


@pytest.fixture
def runtime_env(monkeypatch):
    env = SimpleNamespace(board="Test Board", accelerators=[], entry_points=[], versions={})
    monkeypatch.setattr(hardware, "detect_board_name", lambda **kwargs: env.board)
    monkeypatch.setattr(hardware, "detect_accelerators", lambda **kwargs: list(env.accelerators))
    monkeypatch.setattr(runtime, "_entry_points", lambda group, name=None: list(env.entry_points))
    monkeypatch.setattr(
        runtime,
        "_package_version",
        lambda name: env.versions.get(name),
    )
    return env


def test_describe_backends_empty_without_ort_plugins_or_hardware(runtime_env, monkeypatch):
    runtime_env.board = None
    monkeypatch.setattr(runtime.platform, "machine", lambda: "x86_64")
    assert runtime.describe_backends() == []


def test_describe_backends_ort_entry_does_not_probe_ort_unless_requested(runtime_env, monkeypatch):
    runtime_env.versions["onnxruntime"] = "1.20.1"
    calls = []

    def get_providers():
        calls.append(True)
        return ["TensorrtExecutionProvider", "CPUExecutionProvider"]

    monkeypatch.setitem(sys.modules, "onnxruntime", SimpleNamespace(get_available_providers=get_providers))
    assert runtime.describe_backends() == [{
        "backend": "onnxruntime",
        "provider": "CPUExecutionProvider",
        "hardware": "Test Board",
        "formats": [".onnx"],
        "status": "ready",
        "runtime_version": "1.20.1",
    }]
    assert calls == []
    # Supplying providers explicitly uses them without probing, and the configured provider wins.
    monkeypatch.setenv("OMO_ORT_PROVIDER", "TensorrtExecutionProvider")
    assert runtime.describe_backends(ort_providers=["OpenVINOExecutionProvider", "CPUExecutionProvider"])[0]["provider"] == (
        "TensorrtExecutionProvider"
    )
    assert calls == []
    assert runtime.describe_backends(probe_ort=True)[0]["provider"] == "TensorrtExecutionProvider"
    assert calls == [True]


def test_describe_backends_ort_entry_from_providers_without_package_metadata(runtime_env, monkeypatch):
    monkeypatch.setitem(sys.modules, "onnxruntime", SimpleNamespace(
        get_available_providers=lambda: pytest.fail("unexpected probe")
    ))
    assert runtime.describe_backends(ort_providers=("CUDAExecutionProvider", "CPUExecutionProvider")) == [{
        "backend": "onnxruntime",
        "provider": "CUDAExecutionProvider",
        "hardware": "Test Board",
        "formats": [".onnx"],
        "status": "ready",
    }]


def test_describe_backends_lists_unified_plugins_and_marks_failures(runtime_env):
    def boom():
        raise RuntimeError("boom")

    good = SimpleNamespace(
        name="acme",
        load=lambda: (lambda: SimpleNamespace(describe=lambda: {
            "provider": "AcmeExecutionProvider",
            "formats": [".acme"],
            "version": "1.0",
        })),
    )
    bad = SimpleNamespace(name="broken", load=boom)
    lazy_bad = SimpleNamespace(
        name="raises",
        load=lambda: (lambda: SimpleNamespace(describe=boom)),
    )
    runtime_env.entry_points = [good, bad, lazy_bad]
    assert runtime.describe_backends() == [
        {
            "provider": "AcmeExecutionProvider",
            "formats": [".acme"],
            "version": "1.0",
            "backend": "acme",
            "status": "ready",
            "hardware": "Test Board",
        },
        {"backend": "broken", "hardware": "Test Board", "status": "unavailable"},
        {"backend": "raises", "hardware": "Test Board", "status": "unavailable"},
    ]


def test_describe_backends_plugin_meta_defaults_backend_status_and_hardware(runtime_env):
    ep = SimpleNamespace(
        name="custom",
        load=lambda: (lambda: SimpleNamespace(describe=lambda: {"provider": "CustomEP"})),
    )
    runtime_env.entry_points = [ep]
    assert runtime.describe_backends() == [{
        "provider": "CustomEP",
        "backend": "custom",
        "status": "ready",
        "hardware": "Test Board",
    }]


def test_describe_backends_detects_installed_builtin_drivers_and_dedupes(runtime_env, monkeypatch):
    runtime_env.accelerators = [
        {"id": "rknn", "label": "Rockchip RKNN (RK3588)", "installed": True, "version": "rknn 2.5.0"},
        {"id": "bpu", "label": "D-Robotics RDK BPU", "installed": False},
        {"id": "tensorrt", "label": "NVIDIA TensorRT", "installed": True},
    ]
    runtime_env.entry_points = [SimpleNamespace(
        name="rknn",
        load=lambda: (lambda: SimpleNamespace(describe=lambda: {
            "backend": "rknn", "provider": "PluginRKNN", "formats": [".rknn"],
        })),
    )]
    created = []

    def create(name, options):
        created.append((name, options))
        if name == "bpu":
            raise RuntimeError("driver missing")
        return SimpleNamespace(describe=lambda: {"provider": "HB_HBMRuntime", "formats": [".bin"]})

    monkeypatch.setattr(runtime, "create_backend", create)
    found = runtime.describe_backends()
    # The installed plugin shadows the built-in rknn driver; disabled bpu and non-built-in
    # accelerators are not probed as drivers.
    assert found == [{
        "backend": "rknn",
        "provider": "PluginRKNN",
        "formats": [".rknn"],
        "status": "ready",
        "hardware": "Test Board",
    }]
    assert created == []


def test_describe_backends_builtin_driver_errors_are_reported_unavailable(runtime_env, monkeypatch):
    runtime_env.accelerators = [
        {"id": "rknn", "label": "Rockchip RKNN (RK3588)", "installed": True, "version": "rknn 2.5.0"},
        {"id": "bpu", "label": "D-Robotics RDK BPU", "installed": True},
    ]

    def create(name, options):
        if name == "rknn":
            return SimpleNamespace(describe=lambda: {
                "backend": "rknn", "provider": "RKNNLiteNPU", "formats": [".rknn"],
            })
        raise RuntimeError("missing hbm_runtime")

    monkeypatch.setattr(runtime, "create_backend", create)
    assert runtime.describe_backends() == [
        {
            "backend": "rknn",
            "provider": "RKNNLiteNPU",
            "formats": [".rknn"],
            "hardware": "Rockchip RKNN (RK3588)",
            "runtime_version": "rknn 2.5.0",
            "status": "ready",
        },
        {"backend": "bpu", "hardware": "D-Robotics RDK BPU", "status": "unavailable"},
    ]


def test_describe_model_backends_summarises_verified_artifact_bindings():
    folder = Path("/opt/omo/models")
    selections = {
        "a" * 64: runtime.Selection(folder, {
            "backend": "rknn", "quant": "fp16", "format": ".rknn",
        }, {"core_mask": 0}),
        "b" * 64: runtime.Selection(folder, {
            "backend": "custom", "quant": "int8", "format": ".bin", "provider": "MyProvider",
        }, {}),
        "c" * 64: runtime.Selection(folder, {
            "backend": "bpu", "quant": "int8", "format": ".hbm",
        }, {}),
    }
    assert runtime.describe_model_backends(selections) == {
        "a" * 64: {"backend": "rknn", "precision": "fp16", "artifact": "model.rknn",
                   "provider": "RKNNLiteNPU"},
        "b" * 64: {"backend": "custom", "precision": "int8", "artifact": "model.bin",
                   "provider": "MyProvider"},
        "c" * 64: {"backend": "bpu", "precision": "int8", "artifact": "model.hbm",
                   "provider": "HB_HBMRuntime"},
    }


def test_describe_model_backends_uses_selected_bindings_by_default(runtime_env, monkeypatch):
    folder = Path("/opt/omo/models")
    selection = runtime.Selection(folder, {
        "backend": "tensorrt", "quant": "fp16", "format": ".plan",
    }, {})
    monkeypatch.setattr(runtime, "selected", lambda: {"d" * 64: selection})
    assert runtime.describe_model_backends() == {
        "d" * 64: {"backend": "tensorrt", "precision": "fp16", "artifact": "model.plan"},
    }


def test_resolve_backend_factory_prefers_inference_entry_point_and_rejects_duplicates(monkeypatch):
    calls = []
    loaded = object()

    def entry_points(group, name=None):
        calls.append((group, name))
        return [SimpleNamespace(load=lambda: loaded)]

    monkeypatch.setattr(runtime, "_entry_points", entry_points)
    assert runtime._resolve_backend_factory("acme") == (loaded, "inference")
    assert calls == [(runtime.BACKEND_ENTRY_POINT_GROUP, "acme")]

    monkeypatch.setattr(
        runtime, "_entry_points",
        lambda group, name=None: [SimpleNamespace(), SimpleNamespace()],
    )
    with pytest.raises(ValueError, match="Expected one installed botlab.inference.backends plugin"):
        runtime._resolve_backend_factory("acme")


def test_resolve_backend_factory_builtin_and_legacy_fallbacks(monkeypatch):
    legacy_loaded = object()

    def only_legacy(group, name=None):
        if group == runtime.BACKEND_ENTRY_POINT_GROUP:
            return []
        return [SimpleNamespace(load=lambda: legacy_loaded)]

    monkeypatch.setattr(runtime, "_entry_points", only_legacy)
    assert runtime._resolve_backend_factory("rknn") == (rknn.create_backend, "builtin")
    assert runtime._resolve_backend_factory("bpu") == (bpu.create_backend, "builtin")
    assert runtime._resolve_backend_factory("custom") == (legacy_loaded, "legacy")


def test_resolve_backend_factory_requires_exactly_one_legacy_for_unknown_names(monkeypatch):
    for matches in ([], [SimpleNamespace(), SimpleNamespace()]):
        monkeypatch.setattr(
            runtime, "_entry_points",
            lambda group, name=None, matches=matches: (
                [] if group == runtime.BACKEND_ENTRY_POINT_GROUP else matches
            ),
        )
        with pytest.raises(ValueError, match="botlab.inference.backends.*botlab.hil.backends"):
            runtime._resolve_backend_factory("custom")


def test_create_backend_accepts_unified_contract_or_resident_buffer_shape(monkeypatch):
    seen = []

    class Unified:
        def describe(self):
            return {"backend": "unified"}

        def open(self, source, options=None):
            return None

    unified = Unified()

    def unified_factory(**options):
        seen.append(options)
        return unified

    monkeypatch.setattr(runtime, "_resolve_backend_factory", lambda name: (unified_factory, "inference"))
    assert runtime.create_backend("unified", {"core": 2}) is unified
    assert seen == [{"core": 2}]

    class MissingBind:
        def describe(self):
            return {}

        def load(self, path):
            return None

        def close(self):
            return None

    monkeypatch.setattr(
        runtime, "_resolve_backend_factory",
        lambda name: (lambda **options: MissingBind(), "builtin"),
    )
    with pytest.raises(ValueError, match="missing bind"):
        runtime.create_backend("broken", {})


def test_create_backend_inference_plugin_with_load_still_needs_resident_methods(monkeypatch):
    class Hybrid:
        def describe(self):
            return {}

        def load(self, path):
            return None

        def bind(self, handle):
            return None

    monkeypatch.setattr(
        runtime, "_resolve_backend_factory",
        lambda name: (lambda **options: Hybrid(), "inference"),
    )
    with pytest.raises(ValueError, match="missing close"):
        runtime.create_backend("hybrid", {})


class Port:
    def __init__(self, name, shape, *, dtype="float32", type_=None):
        self.name = name
        self.shape = list(shape)
        if type_ is not None:
            self.type = type_
        else:
            self.dtype = dtype


class UnifiedSession:
    def __init__(self, inputs, outputs, info):
        self._inputs = inputs
        self._outputs = outputs
        self.info = info
        self.bound = None
        self.closed = False

    def get_inputs(self):
        return list(self._inputs)

    def get_outputs(self):
        return list(self._outputs)

    def bind(self, shapes):
        self.bound = SimpleNamespace(
            inputs={"x": np.zeros(shapes["x"], dtype=np.float32)},
            outputs={"y": np.zeros((1, 2), dtype=np.float32)},
        )
        return self.bound

    def close(self):
        self.closed = True


class UnifiedBackend:
    def __init__(self, session):
        self._session = session
        self.opened = []

    def describe(self):
        return {"backend": "acme", "provider": "DefaultEP", "formats": [".acme"]}

    def open(self, source, options=None):
        self.opened.append((source, options))
        return self._session


def accelerator_spec(**overrides):
    spec = {
        "version": 1,
        "backend": "acme",
        "quant": "fp16",
        "format": ".acme",
        "onnx_sha256": "a" * 64,
        "inputs": [{"name": "x", "dtype": "float32", "shape": [1, 2]}],
        "outputs": [{"name": "y", "dtype": "float32", "shape": [1, 2]}],
    }
    spec.update(overrides)
    return spec


def test_accelerator_session_uses_unified_open_and_merges_session_info(tmp_path, monkeypatch):
    session = UnifiedSession(
        [Port("x", [1, 2], type_="tensor(float)")],
        [Port("y", [1, 2])],
        {"provider": "AcmeEP", "runtime_version": "1.2.3", "backend": "ignored"},
    )
    backend = UnifiedBackend(session)
    monkeypatch.setattr(runtime, "create_backend", lambda name, options: backend)
    path = tmp_path / "model.acme"
    path.write_bytes(b"artifact")
    wrapper = runtime.AcceleratorSession(
        accelerator_spec(), path, {"core": 1}, onnx_bytes=b"onnx-bytes"
    )
    assert [(port.name, port.shape) for port in wrapper.get_inputs()] == [("x", (1, 2))]
    assert [(port.name, port.shape) for port in wrapper.get_outputs()] == [("y", (1, 2))]
    source, options = backend.opened[0]
    assert source.resource_id == "a" * 64
    assert source.onnx_bytes == b"onnx-bytes"
    assert source.onnx_sha256 == "a" * 64
    assert source.artifact_path == path
    assert options == {"core": 1}
    assert wrapper.info == {
        "backend": "acme",
        "providers": ["AcmeEP"],
        "provider": "AcmeEP",
        "quant": "fp16",
        "format": ".acme",
        "runtime_version": "1.2.3",
    }
    bound = wrapper.bind({"x": (1, 2)})
    assert bound is session.bound
    assert bound.inputs["x"].dtype == np.float32
    assert session.closed is False
    wrapper.close()
    assert session.closed is True
    wrapper.close()
    assert session.closed is True


def test_accelerator_session_rejects_mismatched_ports_and_closes_unified_session(tmp_path, monkeypatch):
    session = UnifiedSession(
        [Port("x", [1, 2])],
        [Port("y", [1, 3])],
        {"provider": "AcmeEP"},
    )
    monkeypatch.setattr(runtime, "create_backend", lambda name, options: UnifiedBackend(session))
    path = tmp_path / "model.acme"
    path.write_bytes(b"artifact")
    with pytest.raises(ValueError, match="names or shapes differ"):
        runtime.AcceleratorSession(accelerator_spec(), path, {})
    assert session.closed is True


def test_accelerator_session_rejects_backend_that_does_not_match_manifest(tmp_path, monkeypatch):
    backend = SimpleNamespace(describe=lambda: {"backend": "other", "provider": "P", "formats": [".acme"]})
    monkeypatch.setattr(runtime, "create_backend", lambda name, options: backend)
    with pytest.raises(ValueError, match="Backend does not support acme"):
        runtime.AcceleratorSession(accelerator_spec(), tmp_path / "model.acme", {})
    backend = SimpleNamespace(describe=lambda: {"backend": "acme", "provider": "P", "formats": [".other"]})
    monkeypatch.setattr(runtime, "create_backend", lambda name, options: backend)
    with pytest.raises(ValueError, match="Backend does not support acme"):
        runtime.AcceleratorSession(accelerator_spec(), tmp_path / "model.acme", {})


def test_accelerator_session_rejects_bad_bound_buffers(tmp_path, monkeypatch):
    class BadBind(UnifiedSession):
        def bind(self, shapes):
            return SimpleNamespace(
                inputs={"x": np.zeros(shapes["x"], dtype=np.float16)},
                outputs={"y": np.zeros((1, 2), dtype=np.float32)},
            )

    session = BadBind(
        [Port("x", [1, 2])],
        [Port("y", [1, 2])],
        {"provider": "AcmeEP"},
    )
    monkeypatch.setattr(runtime, "create_backend", lambda name, options: UnifiedBackend(session))
    path = tmp_path / "model.acme"
    path.write_bytes(b"artifact")
    wrapper = runtime.AcceleratorSession(accelerator_spec(), path, {})
    with pytest.raises(ValueError, match="expected float32"):
        wrapper.bind({"x": (1, 2)})


# -- gateway runtime record ---------------------------------------------------


def test_runtime_record_reports_hardware_backends_and_model_backends(monkeypatch):
    import botlab.inference as botlab_inference

    selection = runtime.Selection(Path("/opt/omo/models/actor"), {
        "backend": "rknn", "quant": "fp16", "format": ".rknn",
    }, {})
    called = []

    def describe_model_backends(selections):
        called.append(selections)
        return {"a" * 64: {"backend": "rknn", "precision": "fp16", "artifact": "model.rknn",
                           "provider": "RKNNLiteNPU"}}

    monkeypatch.setattr(botlab_inference, "controller_inference_info", lambda: {"provider": "auto"})
    monkeypatch.setattr(hardware, "detect_board_name", lambda **kwargs: "Test Board")
    monkeypatch.setattr(runtime, "describe_backends", lambda **kwargs: [{
        "backend": "onnxruntime", "provider": "CPUExecutionProvider", "status": "ready",
    }])
    monkeypatch.setattr(runtime, "selected", lambda: {"a" * 64: selection})
    monkeypatch.setattr(runtime, "describe_model_backends", describe_model_backends)
    record = manage._runtime_record()
    assert record["hardware"] == "Test Board"
    assert record["backends"] == [{
        "backend": "onnxruntime", "provider": "CPUExecutionProvider", "status": "ready",
    }]
    assert record["model_backends"] == {
        "a" * 64: {"backend": "rknn", "precision": "fp16", "artifact": "model.rknn",
                   "provider": "RKNNLiteNPU"},
    }
    assert record["inference"] == {"provider": "auto", "intra_op_threads": manage.DEFAULT_ORT_THREADS}
    assert called == [{"a" * 64: selection}]


def test_runtime_record_omits_optional_hardware_backend_fields(monkeypatch):
    import botlab.inference as botlab_inference

    monkeypatch.setattr(botlab_inference, "controller_inference_info", lambda: {"provider": "auto"})
    monkeypatch.setattr(hardware, "detect_board_name", lambda **kwargs: None)
    monkeypatch.setattr(runtime, "describe_backends", lambda **kwargs: [])
    monkeypatch.setattr(runtime, "selected", lambda: {})
    record = manage._runtime_record()
    assert "hardware" not in record
    assert "backends" not in record and "model_backends" not in record


# -- install_board accelerator packaging --------------------------------------


def test_install_board_lists_the_seven_initial_accelerators():
    assert set(install_board.ACCELERATORS) == {
        "rknn", "bpu", "tensorrt", "openvino", "qnn", "cann", "huixi",
    }


@pytest.mark.parametrize("value, valid", [
    ("rknn", True),
    ("tensorrt", True),
    ("custom-plugin_2", True),
    ("A", False),
    ("2npu", False),
    ("bad id", False),
    ("x" * 33, False),
    ("", False),
])
def test_accelerator_spec_validates_ids(value, valid):
    if valid:
        assert install_board.accelerator_spec(value) == value
    else:
        with pytest.raises(argparse.ArgumentTypeError):
            install_board.accelerator_spec(value)


def test_download_accelerator_rknn_without_plugin_wheels_delegates_to_download_npu(monkeypatch, tmp_path):
    calls = []
    monkeypatch.setattr(
        install_board, "download_npu",
        lambda folder, tags, version: calls.append((folder, tags, version)),
    )
    folder = tmp_path / "tools"
    tags = ["--abi", "cp310"]
    install_board.download_accelerator("rknn", folder, tags, "rknn 2.5.0 python 3.10")
    assert calls == [(folder, tags, "rknn 2.5.0 python 3.10")]


def test_download_accelerator_rejects_bad_ids_and_missing_plugin_wheels(tmp_path):
    with pytest.raises(ValueError, match="Invalid accelerator id"):
        install_board.download_accelerator("Bad ID", tmp_path / "a", [], "v1")
    for accelerator in ("cann", "bpu", "huixi"):
        with pytest.raises(ValueError, match="requires a vendor or plugin wheel"):
            install_board.download_accelerator(accelerator, tmp_path / accelerator, [], "v1")
    with pytest.raises(ValueError, match="Unknown accelerator.*--plugin-wheel"):
        install_board.download_accelerator("mystery", tmp_path / "mystery", [], "v1")


def test_download_accelerator_copies_plugin_wheels_and_writes_descriptor(tmp_path):
    first = tmp_path / "vendor_plugin-1.0-cp310-cp310-linux_aarch64.whl"
    second = tmp_path / "vendor_dep-2.0-py3-none-any.whl"
    first.write_bytes(b"plugin")
    second.write_bytes(b"dep")
    folder = tmp_path / "tools"
    install_board.download_accelerator(
        "cann", folder, ["--abi", "cp310"], "cann aarch64 python 3.10",
        plugin_wheels=[first, second],
    )
    assert (folder / "wheels" / first.name).read_bytes() == b"plugin"
    assert (folder / "wheels" / second.name).read_bytes() == b"dep"
    assert (folder / "version").read_text(encoding="ascii") == "cann aarch64 python 3.10"
    assert json.loads((folder / "plugins.json").read_text(encoding="utf-8")) == {
        "accelerator": "cann",
        "wheels": [
            {"name": first.name, "sha256": hashlib.sha256(b"plugin").hexdigest()},
            {"name": second.name, "sha256": hashlib.sha256(b"dep").hexdigest()},
        ],
    }


def test_download_accelerator_rejects_missing_or_non_wheel_plugin_files(tmp_path):
    folder = tmp_path / "tools"
    with pytest.raises(ValueError, match="existing .whl"):
        install_board.download_accelerator("cann", folder, [], "v1", plugin_wheels=[tmp_path / "missing.whl"])
    assert not folder.exists()
    bogus = tmp_path / "notes.txt"
    bogus.write_text("not a wheel", encoding="utf-8")
    with pytest.raises(ValueError, match="existing .whl"):
        install_board.download_accelerator("cann", folder, [], "v1", plugin_wheels=[bogus])
    assert not folder.exists()


@pytest.mark.parametrize("accelerator, package", [
    ("openvino", "onnxruntime-openvino"),
    ("qnn", "onnxruntime-qnn"),
    ("tensorrt", "onnxruntime-gpu"),
])
def test_download_accelerator_downloads_ort_provider_wheels(monkeypatch, tmp_path, accelerator, package):
    calls = []

    def run(command, check):
        calls.append(command)
        assert check is True
        assert command[:4] == [sys.executable, "-m", "pip", "--disable-pip-version-check"]
        assert "download" in command and "--only-binary=:all:" in command
        assert command[-1] == package and "--abi" in command and "cp310" in command
        dest = Path(command[command.index("--dest") + 1])
        assert dest.name == "wheels"
        (dest / f"{package}-1.0.whl").write_bytes(b"wheel")

    monkeypatch.setattr(install_board.subprocess, "run", run)
    folder = tmp_path / accelerator
    install_board.download_accelerator(accelerator, folder, ["--abi", "cp310"], "v1")
    assert len(calls) == 1
    assert (folder / "version").read_text(encoding="ascii") == "v1"
    assert (folder / "wheels" / f"{package}-1.0.whl").is_file()


def test_pack_npu_records_accelerator_and_validates_id(tmp_path):
    folder = tmp_path / "tools"
    folder.mkdir()
    (folder / "version").write_text("v1", encoding="ascii")
    info = install_board.pack_npu(folder, tmp_path / "tools.tar.gz", "v1", accelerator="tensorrt")
    assert info["accelerator"] == "tensorrt" and info["version"] == "v1"
    default_info = install_board.pack_npu(folder, tmp_path / "default.tar.gz", "v1")
    assert default_info["accelerator"] == "rknn"
    with pytest.raises(ValueError, match="Invalid accelerator id"):
        install_board.pack_npu(folder, tmp_path / "bad.tar.gz", "v1", accelerator="Bad ID")


def test_pack_bundles_plugin_wheels_and_records_accelerator_metadata(monkeypatch, tmp_path):
    wheel = tmp_path / "my_plugin-1.0-py3-none-any.whl"
    wheel.write_bytes(b"wheel")
    calls = []

    def prepare(folder, tags, revision):
        (folder / "wheels").mkdir()
        (folder / "wheels/pip-25-py3-none-any.whl").write_bytes(b"pip")
        (folder / "onboard_magic_os-0.1-py3-none-any.whl").write_bytes(b"omo")
        (folder / "install_release.py").write_text("install_release.py", encoding="utf-8")
        (folder / "board_services.py").write_text(
            'NPU_ARCHIVE = "npu.tar.gz"\n', encoding="utf-8"
        )

    def download(accelerator, folder, tags, version, *, plugin_wheels=()):
        calls.append((accelerator, list(tags), version, tuple(plugin_wheels)))
        (folder / "wheels").mkdir(parents=True)
        (folder / "wheels" / wheel.name).write_bytes(b"wheel")
        (folder / "plugins.json").write_text(json.dumps({"accelerator": accelerator}), encoding="utf-8")
        (folder / "version").write_text(version, encoding="ascii")

    monkeypatch.setattr(install_board, "prepare", prepare)
    monkeypatch.setattr(install_board, "download_accelerator", download)
    out = tmp_path / "omo.tar"
    platform_board = install_board.platform_spec("aarch64-3.10.12-2.35")
    install_board.pack(out, platform_board, "dev-1", "cann", plugin_wheels=[wheel])
    assert len(calls) == 1
    accelerator, tags, version, wheels = calls[0]
    assert accelerator == "cann" and wheels == (wheel,)
    assert "cp310" in tags and version == "cann aarch64 python 3.10"
    with tarfile.open(out) as archive:
        manifest = json.load(archive.extractfile("omo-upgrade.json"))
    assert manifest["format"] == 2
    assert manifest["npu"]["accelerator"] == "cann"
    assert manifest["npu"]["version"] == "cann aarch64 python 3.10"


@pytest.mark.parametrize("accelerator, plugin_wheels, board, reason", [
    ("Bad ID", (), {"os": "linux", "machine": "aarch64", "implementation": "cpython",
                    "python": [3, 10], "free_threaded": False, "libc": "glibc 2.35"},
     "Invalid accelerator id"),
    ("mystery", (), {"os": "linux", "machine": "aarch64", "implementation": "cpython",
                     "python": [3, 10], "free_threaded": False, "libc": "glibc 2.35"},
     "Unknown accelerator"),
    ("bpu", (), {"os": "linux", "machine": "aarch64", "implementation": "cpython",
                 "python": [3, 10], "free_threaded": False, "libc": "glibc 2.35"},
     "requires a vendor or plugin wheel"),
    ("rknn", (), {"os": "linux", "machine": "x86_64", "implementation": "cpython",
                  "python": [3, 10], "free_threaded": False, "libc": "glibc 2.35"},
     "built for aarch64"),
])
def test_pack_validates_accelerator_before_preparing(monkeypatch, tmp_path, accelerator, plugin_wheels,
                                                    board, reason):
    monkeypatch.setattr(install_board, "prepare", lambda *a, **k: pytest.fail("unexpected prepare"))
    monkeypatch.setattr(install_board, "download_npu", lambda *a: pytest.fail("unexpected download"))
    monkeypatch.setattr(install_board, "download_accelerator", lambda *a, **k: pytest.fail("unexpected download"))
    out = tmp_path / "omo.tar"
    with pytest.raises(ValueError, match=reason):
        install_board.pack(out, board, "dev-1", accelerator, plugin_wheels=plugin_wheels)
    assert not out.exists()


def test_pack_carries_custom_accelerator_with_plugin_wheel(monkeypatch, tmp_path):
    wheel = tmp_path / "custom-1.0-py3-none-any.whl"
    wheel.write_bytes(b"wheel")
    seen = []

    def prepare(folder, tags, revision):
        (folder / "wheels").mkdir()
        (folder / "wheels/pip-25-py3-none-any.whl").write_bytes(b"pip")
        (folder / "onboard_magic_os-0.1-py3-none-any.whl").write_bytes(b"omo")
        (folder / "install_release.py").write_text("install_release.py", encoding="utf-8")
        (folder / "board_services.py").write_text('NPU_ARCHIVE = "npu.tar.gz"\n', encoding="utf-8")

    def download(accelerator, folder, tags, version, *, plugin_wheels=()):
        seen.append((accelerator, version, tuple(plugin_wheels)))
        (folder / "wheels").mkdir(parents=True)
        (folder / "wheels" / wheel.name).write_bytes(b"wheel")
        (folder / "version").write_text(version, encoding="ascii")

    monkeypatch.setattr(install_board, "prepare", prepare)
    monkeypatch.setattr(install_board, "download_accelerator", download)
    out = tmp_path / "custom.tar"
    install_board.pack(out, install_board.platform_spec("aarch64-3.10.12-2.35"), "dev-1",
                       "my-plugin", plugin_wheels=[wheel])
    assert seen and seen[0][0] == "my-plugin" and seen[0][2] == (wheel,)
    with tarfile.open(out) as archive:
        manifest = json.load(archive.extractfile("omo-upgrade.json"))
    assert manifest["npu"]["accelerator"] == "my-plugin"


# -- plugin catalog builder ---------------------------------------------------


def write_tar(path: Path, manifest: dict | None = None, payload: bytes = b"package") -> Path:
    with tarfile.open(path, "w") as archive:
        if manifest is not None:
            raw = json.dumps(manifest).encode("utf-8")
            info = tarfile.TarInfo("omo-upgrade.json")
            info.size = len(raw)
            import io
            archive.addfile(info, io.BytesIO(raw))
        info = tarfile.TarInfo("payload.bin")
        info.size = len(payload)
        import io
        archive.addfile(info, io.BytesIO(payload))
    return path


@pytest.fixture
def package_tar(tmp_path):
    return write_tar(tmp_path / "package.tar", {"format": 2, "revision": "dev-1"})


def test_make_entry_defaults_to_relative_bos_key_with_digest(tmp_path, package_tar):
    entry = build_plugin_catalog.make_entry(
        package_tar,
        revision="dev-20261224",
        platform="aarch64-3.10.12-2.35",
        accelerator="tensorrt",
        version="10.0",
    )
    digest = hashlib.sha256(package_tar.read_bytes()).hexdigest()
    assert entry == {
        "revision": "dev-20261224",
        "platform": "aarch64-3.10.12-2.35",
        "accelerator": "tensorrt",
        "url": f"dev-20261224/aarch64-3.10.12-2.35/tensorrt-{digest[:8]}.tar",
        "sha256": digest,
        "bytes": package_tar.stat().st_size,
        "version": "10.0",
    }
    no_version = build_plugin_catalog.make_entry(
        package_tar, revision="dev-1", platform="aarch64-3.10.12-2.35", accelerator="rknn", version="  "
    )
    assert "version" not in no_version
    blank_version = build_plugin_catalog.make_entry(
        package_tar, revision="dev-1", platform="aarch64-3.10.12-2.35", accelerator="rknn"
    )
    assert "version" not in blank_version


@pytest.mark.parametrize("url", [
    "https://cdn.example.com/omo/pkg.tar",
    "/api/omo/plugins/pkg.tar",
    "releases/dev-1/pkg.tar",
    "http://localhost:8000/pkg.tar",
    "http://127.0.0.1/pkg.tar",
    "http://[::1]:8000/pkg.tar",
])
def test_make_entry_accepts_supported_urls(package_tar, url):
    entry = build_plugin_catalog.make_entry(
        package_tar, revision="dev-1", platform="aarch64-3.10.12-2.35", accelerator="rknn", url=url
    )
    assert entry["url"] == url


@pytest.mark.parametrize("url", [
    "", "   ", "http://example.com/pkg.tar", "ftp://example.com/pkg.tar",
    "//evil.example/pkg.tar", "https://", "https://example.com/a b.tar",
    "../pkg.tar", "releases/../pkg.tar", "releases/./pkg.tar", "a//b.tar",
])
def test_make_entry_rejects_unsafe_or_invalid_urls(tmp_path, url):
    tar = write_tar(tmp_path / "pkg.tar")
    with pytest.raises(ValueError, match="Invalid relative BOS key or URL"):
        build_plugin_catalog.make_entry(
            tar, revision="dev-1", platform="aarch64-3.10.12-2.35", accelerator="rknn", url=url
        )


@pytest.mark.parametrize("field, value", [
    ("revision", ""),
    ("revision", "x" * 129),
    ("revision", 7),
    ("platform", "aarch64-3.10-2.35"),
    ("platform", "arm64-3.10.12-2.35"),
    ("platform", "aarch64-3.10.12-3.35"),
    ("platform", None),
    ("accelerator", "Bad"),
    ("accelerator", "2npu"),
    ("accelerator", None),
    ("version", 7),
    ("url", 7),
])
def test_make_entry_rejects_invalid_metadata(package_tar, field, value):
    kwargs = {"revision": "dev-1", "platform": "aarch64-3.10.12-2.35", "accelerator": "rknn"}
    kwargs[field] = value
    with pytest.raises(ValueError):
        build_plugin_catalog.make_entry(package_tar, **kwargs)


def test_make_entry_rejects_missing_empty_or_oversized_archive(tmp_path, monkeypatch):
    with pytest.raises(ValueError, match="Package archive not found"):
        build_plugin_catalog.make_entry(
            tmp_path / "missing.tar", revision="dev-1",
            platform="aarch64-3.10.12-2.35", accelerator="rknn",
        )
    empty = tmp_path / "empty.tar"
    empty.write_bytes(b"")
    with pytest.raises(ValueError, match="Archive size 0 out of range"):
        build_plugin_catalog.make_entry(
            empty, revision="dev-1", platform="aarch64-3.10.12-2.35", accelerator="rknn"
        )
    tar = write_tar(tmp_path / "pkg.tar", payload=b"12345")
    monkeypatch.setattr(build_plugin_catalog, "MAX_ARCHIVE", 2)
    with pytest.raises(ValueError, match="out of range"):
        build_plugin_catalog.make_entry(
            tar, revision="dev-1", platform="aarch64-3.10.12-2.35", accelerator="rknn"
        )


def valid_entry(**overrides):
    entry = {
        "revision": "dev-1",
        "platform": "aarch64-3.10.12-2.35",
        "accelerator": "rknn",
        "url": "https://cdn.example.com/pkg.tar",
        "sha256": "a" * 64,
        "bytes": 123,
    }
    entry.update(overrides)
    return entry


def test_validate_catalog_accepts_and_normalizes_valid_entries():
    catalog = {
        "schema": 1,
        "packages": [
            {**valid_entry(revision=" dev-1 ", accelerator=" rknn "), "version": " 2.5 "},
            valid_entry(accelerator="tensorrt", platform="x86_64-3.11.4-2.31",
                        url="releases/pkg.tar", bytes=456),
        ],
    }
    result = build_plugin_catalog.validate_catalog(catalog)
    assert result == {
        "schema": 1,
        "packages": [
            {**valid_entry(version="2.5"), "version": "2.5"},
            valid_entry(accelerator="tensorrt", platform="x86_64-3.11.4-2.31",
                        url="releases/pkg.tar", bytes=456),
        ],
    }
    assert build_plugin_catalog.build_catalog([valid_entry()]) == {
        "schema": 1, "packages": [valid_entry()],
    }


@pytest.mark.parametrize("catalog, reason", [
    ([], "expected schema 1"),
    ({"schema": 2, "packages": []}, "expected schema 1"),
    ({"schema": True, "packages": []}, "expected schema 1"),
    ({"schema": 1, "packages": {}}, "expected packages list"),
    ({"schema": 1, "packages": ["x"]}, "Invalid catalog entry"),
    ({"schema": 1, "packages": [valid_entry(revision="")]}, "Missing or invalid 'revision'"),
    ({"schema": 1, "packages": [valid_entry(revision="x" * 129)]}, "Invalid revision"),
    ({"schema": 1, "packages": [valid_entry(platform="bad")]}, "Invalid platform"),
    ({"schema": 1, "packages": [valid_entry(accelerator="Bad")]}, "Invalid accelerator"),
    ({"schema": 1, "packages": [valid_entry(url="http://example.com/a.tar")]}, "Invalid package URL"),
    ({"schema": 1, "packages": [valid_entry(url="releases/../a.tar")]}, "Invalid package URL"),
    ({"schema": 1, "packages": [valid_entry(sha256="A" * 64)]}, "Invalid sha256"),
    ({"schema": 1, "packages": [valid_entry(bytes=0)]}, "Invalid bytes"),
    ({"schema": 1, "packages": [valid_entry(bytes=True)]}, "Invalid bytes"),
    ({"schema": 1, "packages": [valid_entry(bytes="12")]}, "Invalid bytes"),
    ({"schema": 1, "packages": [valid_entry(), valid_entry()]}, "Duplicate catalog entry"),
])
def test_validate_catalog_rejects_malformed_catalogs(catalog, reason):
    with pytest.raises(ValueError, match=reason):
        build_plugin_catalog.validate_catalog(catalog)


def test_parse_package_arg_accepts_short_and_override_forms(tmp_path):
    tar = tmp_path / "pkg.tar"
    assert build_plugin_catalog._parse_package_arg(str(tar)) == (tar, None, None, None)
    assert build_plugin_catalog._parse_package_arg(
        f"{tar}::dev-2::x86_64-3.11.4-2.31::openvino"
    ) == (tar, "dev-2", "x86_64-3.11.4-2.31", "openvino")
    for invalid in ("a::b", "a::b::c", "a::b::c::d::e"):
        with pytest.raises(argparse.ArgumentTypeError):
            build_plugin_catalog._parse_package_arg(invalid)


def test_catalog_cli_reads_manifest_override_specs_and_writes_output(tmp_path):
    tar = write_tar(tmp_path / "npu.tar", {
        "format": 2,
        "revision": "dev-1",
        "npu": {"accelerator": "tensorrt", "version": "10.0"},
    })
    out = tmp_path / "out/omo-plugins.json"
    assert build_plugin_catalog.main([
        "--tar", str(tar),
        "--platform", "aarch64-3.10.12-2.35",
        "--out", str(out),
    ]) == 0
    payload = json.loads(out.read_text(encoding="utf-8"))
    expected = build_plugin_catalog.make_entry(
        tar, revision="dev-1", platform="aarch64-3.10.12-2.35",
        accelerator="tensorrt", version="10.0",
    )
    assert payload == {"schema": 1, "packages": [expected]}
    assert not list(out.parent.glob("*.part"))

    override = build_plugin_catalog.main([
        "--tar", f"{tar}::dev-2::x86_64-3.11.4-2.31::openvino",
        "--revision", "ignored", "--platform", "ignored", "--accelerator", "ignored",
        "--version", "2026.1",
        "--out", str(out),
    ])
    assert override == 0
    overridden = json.loads(out.read_text(encoding="utf-8"))["packages"][0]
    assert overridden["revision"] == "dev-2"
    assert overridden["platform"] == "x86_64-3.11.4-2.31"
    assert overridden["accelerator"] == "openvino"
    assert overridden["version"] == "2026.1"
    assert overridden["url"].startswith("dev-2/x86_64-3.11.4-2.31/openvino-")


def test_catalog_cli_defaults_to_rknn_and_stdout_when_manifest_lacks_npu(tmp_path, capsys):
    tar = write_tar(tmp_path / "plain.tar", {"format": 1, "revision": "dev-3"})
    assert build_plugin_catalog.main([
        "--tar", str(tar), "--platform", "aarch64-3.10.12-2.35",
    ]) == 0
    output = json.loads(capsys.readouterr().out)
    assert output["schema"] == 1
    entry = output["packages"][0]
    assert entry["revision"] == "dev-3" and entry["accelerator"] == "rknn"
    assert "version" not in entry


def test_catalog_cli_requires_tar_and_valid_specs(tmp_path):
    with pytest.raises(SystemExit):
        build_plugin_catalog.main([])
    with pytest.raises(SystemExit):
        build_plugin_catalog.main(["--tar", "a::b"])


# -- built-in ORT execution-provider thin adapters ----------------------------


class _FakeOrtPort:
    def __init__(self, name, shape, type_="tensor(float)"):
        self.name, self.shape, self.type = name, list(shape), type_


class _FakeOrtSession:
    def __init__(self, providers):
        self._providers = list(providers)
        self.fallback_disabled = False

    def get_providers(self):
        return list(self._providers)

    def get_inputs(self):
        return [_FakeOrtPort("x", [1, 2])]

    def get_outputs(self):
        return [_FakeOrtPort("y", [1, 2])]

    def disable_fallback(self):
        self.fallback_disabled = True


def fake_ort_runtime(monkeypatch, available, *, active=None):
    ort = pytest.importorskip("onnxruntime")
    calls = []

    def make_session(data, sess_options=None, providers=None):
        calls.append({"data": data, "providers": list(providers), "options": sess_options})
        chosen = active
        if chosen is None:
            chosen = [item[0] if isinstance(item, tuple) else item for item in providers]
        return _FakeOrtSession(chosen)

    monkeypatch.setattr(ort, "get_available_providers", lambda: list(available))
    monkeypatch.setattr(ort, "InferenceSession", make_session)
    return calls


@pytest.mark.parametrize("factory_name, backend_name, provider, fallback, options", [
    ("create_tensorrt_backend", "tensorrt", "TensorrtExecutionProvider",
     ("CUDAExecutionProvider", "CPUExecutionProvider"),
     {"trt_fp16_enable": True, "trt_engine_cache_enable": True}),
    ("create_openvino_backend", "openvino", "OpenVINOExecutionProvider",
     ("CPUExecutionProvider",), None),
    ("create_qnn_backend", "qnn", "QNNExecutionProvider",
     ("CPUExecutionProvider",), None),
    ("create_cann_backend", "cann", "CANNExecutionProvider",
     ("CPUExecutionProvider",), None),
])
def test_ort_ep_adapters_pass_provider_options_and_fallbacks(
    monkeypatch, factory_name, backend_name, provider, fallback, options,
):
    from botlab.inference import ModelSource

    calls = fake_ort_runtime(monkeypatch, [provider, *fallback])
    backend = getattr(ort_ep, factory_name)()
    assert backend.name == backend_name
    assert backend.provider == provider
    assert backend.fallback_providers == fallback
    assert backend.provider_options == options
    description = backend.describe()
    assert description["backend"] == backend_name
    assert description["provider"] == provider
    session = backend.open(ModelSource.from_bytes("model", b"onnx"))
    passed = calls[0]["providers"]
    assert passed[0] == ((provider, options) if options else provider)
    passed_names = [item[0] if isinstance(item, tuple) else item for item in passed]
    assert passed_names == [provider, *fallback]
    assert session.info["backend"] == backend_name
    assert session.info["provider"] == provider
    assert session.info["fallback_providers"] == list(fallback)
    if options:
        assert session.info["provider_options"] == options
    assert session.get_providers() == passed_names


def test_tensorrt_provider_options_and_fallbacks_are_overridable(monkeypatch):
    from botlab.inference import ModelSource

    calls = fake_ort_runtime(monkeypatch, ["TensorrtExecutionProvider", "CPUExecutionProvider"])
    custom = {"trt_fp16_enable": False}
    backend = ort_ep.create_tensorrt_backend(
        provider_options=custom, fallback_providers=("CPUExecutionProvider",),
    )
    assert backend.provider_options == custom
    assert backend.fallback_providers == ("CPUExecutionProvider",)
    backend.open(ModelSource.from_bytes("model", b"onnx"))
    assert calls[0]["providers"] == [("TensorrtExecutionProvider", custom), "CPUExecutionProvider"]


@pytest.mark.parametrize("factory_name, provider", [
    ("create_tensorrt_backend", "TensorrtExecutionProvider"),
    ("create_openvino_backend", "OpenVINOExecutionProvider"),
    ("create_qnn_backend", "QNNExecutionProvider"),
    ("create_cann_backend", "CANNExecutionProvider"),
])
def test_ort_ep_adapters_hard_fail_when_primary_provider_is_unavailable(
    monkeypatch, factory_name, provider,
):
    from botlab.inference import ModelSource

    fake_ort_runtime(monkeypatch, ["CPUExecutionProvider"])
    backend = getattr(ort_ep, factory_name)()
    with pytest.raises(RuntimeError, match=provider):
        backend.open(ModelSource.from_bytes("model", b"onnx"))


def test_tensorrt_adapter_rejects_cpu_fallback_when_primary_ep_fails_to_initialize(monkeypatch):
    from botlab.inference import ModelSource

    fake_ort_runtime(
        monkeypatch,
        ["TensorrtExecutionProvider", "CUDAExecutionProvider", "CPUExecutionProvider"],
        active=["CPUExecutionProvider"],
    )
    with pytest.raises(RuntimeError, match="failed to initialize"):
        ort_ep.create_tensorrt_backend().open(ModelSource.from_bytes("model", b"onnx"))


# -- built-in Huixi thin adapter ----------------------------------------------


class _FakeHuixiHandle:
    def __init__(self):
        self.inputs = [SimpleNamespace(name="x", shape=[1, 2], dtype="float32")]
        self.outputs = [SimpleNamespace(name="y", shape=[1, 2], dtype="float32")]
        self.calls = []
        self.closed = 0

    def get_inputs(self):
        return list(self.inputs)

    def get_outputs(self):
        return list(self.outputs)

    def run(self, feeds):
        self.calls.append(feeds)
        return {"y": feeds["x"] * 2.0}

    def close(self):
        self.closed += 1


def test_huixi_backend_hard_fails_without_sdk_or_adapter_plugin(monkeypatch):
    from botlab.inference import ModelSource

    monkeypatch.delenv("OMO_HUIXI_RUNTIME", raising=False)
    monkeypatch.setattr(huixi, "_DEFAULT_RUNTIME_MODULES", ())
    backend = runtime.create_backend("huixi", {})
    assert backend.name == "huixi"
    assert backend.describe()["backend"] == "huixi"
    with pytest.raises(
        RuntimeError,
        match="Huixi NPU runtime SDK.*OMO_HUIXI_RUNTIME.*botlab.inference.backends",
    ):
        backend.open(ModelSource.from_bytes("model", b"onnx"))

    with pytest.raises(RuntimeError, match="Cannot import Huixi NPU runtime module.*OMO_HUIXI_RUNTIME"):
        huixi.create_backend(runtime_module="missing_huixi_runtime_module").open(
            ModelSource.from_bytes("model", b"onnx")
        )
    with pytest.raises(RuntimeError, match="exposes neither load\\(\\) nor open\\(\\)"):
        huixi.create_backend(runtime_module=SimpleNamespace()).open(
            ModelSource.from_bytes("model", b"onnx")
        )


def test_huixi_backend_runs_resident_float32_buffers_with_runtime_module(tmp_path):
    from botlab.inference import ModelSource

    handle = _FakeHuixiHandle()
    loaded = []

    def load(path):
        loaded.append(path)
        return handle

    backend = runtime.create_backend("huixi", {"runtime_module": SimpleNamespace(load=load)})
    artifact = tmp_path / "model.onnx"
    artifact.write_bytes(b"compiled")
    model = ModelSource.from_bytes("m", b"onnx", artifact_path=artifact)
    session = backend.open(model)
    assert loaded == [str(artifact)]
    assert [(p.name, p.shape, p.dtype) for p in session.get_inputs()] == [("x", (1, 2), "float32")]
    assert [(p.name, p.shape, p.dtype) for p in session.get_outputs()] == [("y", (1, 2), "float32")]
    assert session.info["backend"] == "huixi"
    assert session.info["provider"] == "HuixiNPU"
    assert session.info["onnx_sha256"] == model.onnx_sha256
    bound = session.bind({"x": (1, 2)})
    assert bound.inputs["x"].dtype == np.float32 and bound.outputs["y"].dtype == np.float32
    bound.inputs["x"][:] = np.array([[1.0, 2.0]], dtype=np.float32)
    bound.run()
    assert np.array_equal(bound.outputs["y"], np.array([[2.0, 4.0]], dtype=np.float32))
    with pytest.raises(ValueError, match="Unknown Huixi input shape"):
        session.bind({"other": (1, 2)})
    session.close()
    assert handle.closed == 1
    with pytest.raises(RuntimeError, match="closed"):
        session.bind({})
    session.close()
    assert handle.closed == 1


def test_huixi_backend_uses_OMO_HUIXI_RUNTIME_env_and_open_options(monkeypatch, tmp_path):
    from botlab.inference import ModelSource

    handle = _FakeHuixiHandle()
    calls = []
    fake_module = SimpleNamespace(open=lambda path: calls.append(path) or handle)
    monkeypatch.setitem(sys.modules, "fake_huixi_vendor_runtime", fake_module)
    monkeypatch.setenv("OMO_HUIXI_RUNTIME", "fake_huixi_vendor_runtime")
    session = huixi.create_backend().open(ModelSource.from_bytes("m", b"vendor-bytes"))
    assert calls == [b"vendor-bytes"]
    assert session.get_inputs()[0].name == "x"
    session.close()

    other = _FakeHuixiHandle()
    source = tmp_path / "model.onnx"
    source.write_bytes(b"model")
    session = huixi.create_backend().open(
        ModelSource.from_bytes("m", b"onnx", artifact_path=source),
        {"runtime_module": SimpleNamespace(load=lambda path: other)},
    )
    assert session.bind({}).outputs["y"].shape == (1, 2)
    session.close()
    assert other.closed == 1


def test_huixi_backend_loads_runtime_from_env_file(monkeypatch, tmp_path):
    from botlab.inference import ModelSource

    runtime_file = tmp_path / "huixi_runtime.py"
    runtime_file.write_text(
        "class Handle:\n"
        "    def get_inputs(self):\n"
        "        return [{'name': 'x', 'shape': [1, 2], 'dtype': 'float32'}]\n"
        "    def get_outputs(self):\n"
        "        return [{'name': 'y', 'shape': [1, 2], 'dtype': 'float32'}]\n"
        "    def run(self, feeds):\n"
        "        return {'y': [[v * 3 for v in row] for row in feeds['x'].tolist()]}\n"
        "def open(path):\n"
        "    return Handle()\n",
        encoding="utf-8",
    )
    monkeypatch.setenv("OMO_HUIXI_RUNTIME", str(runtime_file))
    session = huixi.create_backend().open(ModelSource.from_bytes("m", b"onnx"))
    bound = session.bind({"x": (1, 2)})
    bound.inputs["x"][0, 0] = 2.0
    bound.run()
    assert bound.outputs["y"][0, 0] == 6.0
    session.close()


def test_huixi_backend_rejects_non_float32_ports():
    from botlab.inference import ModelSource

    handle = _FakeHuixiHandle()
    handle.inputs = [SimpleNamespace(name="x", shape=[1, 2], dtype="float16")]
    with pytest.raises(ValueError, match="requires float32"):
        huixi.create_backend(runtime_module=SimpleNamespace(load=lambda path: handle)).open(
            ModelSource.from_bytes("m", b"onnx")
        )


def test_open_selected_uses_builtin_huixi_unified_adapter(tmp_path):
    handle = _FakeHuixiHandle()
    options = {"runtime_module": SimpleNamespace(load=lambda path: handle)}
    model = b"onnx-model"
    artifact = b"compiled-huixi"
    folder = tmp_path / "accelerator"
    folder.mkdir()
    (folder / "model.onnx").write_bytes(artifact)
    spec = {
        "version": 1, "backend": "huixi", "quant": "fp16", "format": ".onnx",
        "onnx_sha256": hashlib.sha256(model).hexdigest(),
        "artifact_sha256": hashlib.sha256(artifact).hexdigest(),
        "inputs": [{"name": "x", "dtype": "float32", "shape": [1, 2]}],
        "outputs": [{"name": "y", "dtype": "float32", "shape": [1, 2]}],
    }
    raw = json.dumps(spec).encode("utf-8")
    (folder / "manifest.json").write_bytes(raw)
    (folder / "verified.json").write_text(json.dumps({
        "passed": True,
        "manifest_sha256": hashlib.sha256(raw).hexdigest(),
        "options": {},
    }), encoding="utf-8")
    selection = runtime.Selection(folder, spec, options)
    session = runtime.open_selected(model, {spec["onnx_sha256"]: selection})
    assert session is not None
    assert [(p.name, p.shape) for p in session.get_inputs()] == [("x", (1, 2))]
    bound = session.bind({"x": (1, 2)})
    bound.inputs["x"][:] = 1.5
    bound.run()
    assert np.array_equal(bound.outputs["y"], np.full((1, 2), 3.0, dtype=np.float32))
    session.close()
    assert handle.closed == 1


# -- extensibility: direct module specs, third-party entry points and overrides


def test_create_backend_loads_unforeseen_vendor_via_direct_module_factory(monkeypatch):
    seen = []
    session = UnifiedSession(
        [Port("x", [1, 2])], [Port("y", [1, 2])], {"provider": "MysteryNPU"},
    )

    class MysteryBackend:
        def __init__(self, gain=1):
            self.gain = gain
            self.name = "mystery"

        def describe(self):
            return {"backend": "mystery", "provider": "MysteryNPU", "formats": [".mx"]}

        def open(self, source, options=None):
            return session

    def factory(**options):
        seen.append(options)
        return MysteryBackend(**options)

    monkeypatch.setitem(sys.modules, "unforeseen_vendor_runtime", SimpleNamespace(factory=factory))
    monkeypatch.setattr(runtime, "_entry_points", lambda group, name=None: [])
    backend = runtime.create_backend("unforeseen_vendor_runtime:factory", {"gain": 4})
    assert isinstance(backend, MysteryBackend) and backend.gain == 4
    assert seen == [{"gain": 4}]
    with pytest.raises(ValueError, match="Expected module:factory"):
        runtime.create_backend(":factory", {})
    with pytest.raises(ValueError, match="Cannot import backend module"):
        runtime.create_backend("missing_unforeseen_vendor:factory", {})
    with pytest.raises(ValueError, match="not found"):
        runtime.create_backend("unforeseen_vendor_runtime:missing", {})
    monkeypatch.setitem(sys.modules, "unforeseen_vendor_runtime", SimpleNamespace(value=3))
    with pytest.raises(ValueError, match="not callable"):
        runtime.create_backend("unforeseen_vendor_runtime:value", {})


def test_create_backend_uses_third_party_inference_entry_point(monkeypatch, runtime_env):
    session = UnifiedSession(
        [Port("x", [1, 2])], [Port("y", [1, 2])], {"provider": "AcmeEP"},
    )
    backend = UnifiedBackend(session)
    backend.describe = lambda: {
        "provider": "AcmeEP", "formats": [".acme"], "version": "1.0",
    }
    seen = []

    def factory(**options):
        seen.append(options)
        return backend

    ep = SimpleNamespace(name="acme", load=lambda: factory)
    monkeypatch.setattr(
        runtime, "_entry_points",
        lambda group, name=None: [ep] if group == runtime.BACKEND_ENTRY_POINT_GROUP else [],
    )
    assert runtime.create_backend("acme", {"core": 2}) is backend
    assert seen == [{"core": 2}]
    assert runtime.describe_backends() == [{
        "provider": "AcmeEP", "formats": [".acme"], "version": "1.0",
        "backend": "acme", "status": "ready", "hardware": "Test Board",
    }]


def test_external_entry_point_overrides_omo_builtin_and_recursive_one_does_not_loop(
    monkeypatch, runtime_env,
):
    external_backend = SimpleNamespace(
        name="tensorrt",
        describe=lambda: {"backend": "tensorrt", "provider": "ExternalTRT", "formats": [".onnx"]},
        open=lambda source, options=None: None,
    )
    own = SimpleNamespace(
        name="tensorrt",
        value="omo.acceleration.ort_ep:create_tensorrt_backend",
        dist=SimpleNamespace(name="onboard-magic-os"),
        load=lambda: pytest.fail("OMO built-in entry point should not win over third-party plugin"),
    )
    external = SimpleNamespace(
        name="tensorrt",
        value="thirdparty_vendor.plugin:create",
        dist=SimpleNamespace(name="thirdparty-vendor-plugin"),
        load=lambda: (lambda **options: external_backend),
    )
    monkeypatch.setattr(
        runtime, "_entry_points",
        lambda group, name=None: (
            [own, external] if group == runtime.BACKEND_ENTRY_POINT_GROUP and name == "tensorrt" else []
        ),
    )
    assert runtime.create_backend("tensorrt", {}) is external_backend

    recursive = SimpleNamespace(
        name="tensorrt",
        value="omo.acceleration.runtime:create_backend",
        dist=SimpleNamespace(name="onboard-magic-os"),
        load=lambda: runtime.create_backend,
    )
    monkeypatch.setattr(
        runtime, "_entry_points",
        lambda group, name=None: [recursive] if group == runtime.BACKEND_ENTRY_POINT_GROUP else [],
    )
    backend = runtime.create_backend("tensorrt", {})
    assert isinstance(backend, ort_ep.OrtEpBackend)
    assert backend.name == "tensorrt"
    descriptions = runtime.describe_backends()
    assert descriptions == [{
        "backend": "tensorrt", "hardware": "Test Board", "status": "unavailable",
    }]


def test_resolve_backend_factory_covers_all_builtin_thin_adapters(monkeypatch):
    monkeypatch.setattr(runtime, "_entry_points", lambda group, name=None: [])
    expected = {
        "rknn": rknn.create_backend,
        "bpu": bpu.create_backend,
        "tensorrt": ort_ep.create_tensorrt_backend,
        "openvino": ort_ep.create_openvino_backend,
        "qnn": ort_ep.create_qnn_backend,
        "cann": ort_ep.create_cann_backend,
        "huixi": huixi.create_backend,
    }
    for name, factory in expected.items():
        resolved, source = runtime._resolve_backend_factory(name)
        assert resolved is factory and source == "builtin"


def test_pyproject_registers_all_seven_builtin_backends_without_recursive_entry_point():
    try:
        import tomllib
    except ImportError:  # Python < 3.11
        tomli = pytest.importorskip("tomli")
        tomllib = tomli
    pyproject = Path(__file__).resolve().parents[2] / "pyproject.toml"
    data = tomllib.loads(pyproject.read_text(encoding="utf-8"))
    entries = data["project"]["entry-points"]["botlab.inference.backends"]
    assert set(entries) == {"rknn", "bpu", "tensorrt", "openvino", "qnn", "cann", "huixi"}
    assert all("omo.acceleration.runtime:" not in value for value in entries.values())
    assert entries["tensorrt"] == "omo.acceleration.ort_ep:create_tensorrt_backend"
    assert entries["huixi"] == "omo.acceleration.huixi:create_backend"


def test_describe_backends_builtin_ort_ep_never_probes_ort_in_gateway(monkeypatch, runtime_env):
    monkeypatch.setitem(
        sys.modules,
        "onnxruntime",
        SimpleNamespace(get_available_providers=lambda: pytest.fail("probed ORT in gateway")),
    )
    own_trt = SimpleNamespace(
        name="tensorrt",
        value="omo.acceleration.ort_ep:create_tensorrt_backend",
        dist=SimpleNamespace(name="onboard-magic-os"),
        load=lambda: ort_ep.create_tensorrt_backend,
    )
    own_ov = SimpleNamespace(
        name="openvino",
        value="omo.acceleration.ort_ep:create_openvino_backend",
        dist=SimpleNamespace(name="onboard-magic-os"),
        load=lambda: ort_ep.create_openvino_backend,
    )
    runtime_env.entry_points = [own_trt, own_ov]
    # Uninstalled built-ins are skipped without probing ORT.
    runtime_env.accelerators = [{"id": "tensorrt", "label": "NVIDIA TensorRT", "installed": False}]
    assert runtime.describe_backends() == []

    # Installed built-in ORT EP reports static metadata without probing ORT when probe_ort=False.
    runtime_env.accelerators = [{"id": "tensorrt", "label": "NVIDIA TensorRT", "installed": True}]
    described = runtime.describe_backends()
    assert len(described) == 1
    assert described[0]["backend"] == "tensorrt"
    assert described[0]["provider"] == "TensorrtExecutionProvider"
    assert described[0]["status"] == "ready"
    assert described[0]["formats"] == [".onnx"]


def test_detect_accelerators_ignores_omo_builtin_entry_points_for_installed_flag(monkeypatch, tmp_path):
    compat = tmp_path / "compatible"
    compat.write_bytes(b"nvidia,tegra234\x00")
    monkeypatch.setattr(hardware, "_has_module", lambda name: False)
    monkeypatch.setattr(hardware, "_package_version", lambda *names: None)
    monkeypatch.setattr(
        hardware,
        "_group_entry_points",
        lambda group=hardware.BACKEND_ENTRY_POINT_GROUP: [
            SimpleNamespace(
                name="tensorrt",
                value="omo.acceleration.ort_ep:create_tensorrt_backend",
                dist=SimpleNamespace(name="onboard-magic-os"),
            ),
        ],
    )
    detected = hardware.detect_accelerators(
        compatible_path=compat,
        machine="aarch64",
        python_version=(3, 12),
        ort_providers=(),
        npu_dir=tmp_path / "missing-npu",
    )
    assert detected == [{
        "id": "tensorrt",
        "label": "NVIDIA TensorRT",
        "installed": False,
        "online_install": True,
    }]
