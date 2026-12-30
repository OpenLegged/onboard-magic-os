"""Zero-dependency edge board and hardware accelerator probing for OMO.

All filesystem paths and runtime probes live behind module-level constants or
helpers so unit tests can mock sysfs/device-tree/provider state cleanly.
"""

from __future__ import annotations

import importlib.metadata
import importlib.util
import platform
import re
import sys
from collections.abc import Collection
from pathlib import Path
from typing import Any

ACCELERATOR_ID_RE = re.compile(r"^[a-z][a-z0-9_-]{0,31}$")
BACKEND_ENTRY_POINT_GROUP = "botlab.inference.backends"

DEVICE_TREE_COMPATIBLE = Path("/proc/device-tree/compatible")
DEVICE_TREE_MODEL = Path("/proc/device-tree/model")
BOARD_INFO = Path("/sys/class/boardinfo")
SOC_INFO_NAME = Path("/sys/class/socinfo/soc_name")
DMI_PRODUCT_NAME = Path("/sys/devices/virtual/dmi/id/product_name")
NV_TEGRA_RELEASE = Path("/etc/nv_tegra_release")
NVIDIA_DEVICE = Path("/dev/nvidia0")
CPUINFO = Path("/proc/cpuinfo")
ASCEND_DEVICE = Path("/dev/davinci0")
ASCEND_DIR = Path("/usr/local/Ascend")
HUIXI_DEVICE = Path("/dev/huixi0")
HUIXI_DIR = Path("/opt/huixi")

_ROCKCHIP_RE = re.compile(r"rockchip,(rk3588|rk3576|rk3568|rk3566|rk3562)")
_BPU_RE = re.compile(r"(?:d-robotics|horizon|hobot),", re.IGNORECASE)
_NVIDIA_RE = re.compile(r"nvidia,", re.IGNORECASE)
_QCOM_RE = re.compile(r"(?:qcom|qualcomm),", re.IGNORECASE)
_ASCEND_RE = re.compile(r"hisilicon,ascend", re.IGNORECASE)
_HUIXI_RE = re.compile(r"huixi,", re.IGNORECASE)

_GENERIC_DMI_NAMES = frozenset({
    "",
    "default string",
    "system product name",
    "to be filled by o.e.m.",
    "not specified",
    "none",
    "unknown",
})


def npu_home() -> Path:
    return Path.home() / ".omo" / "npu"


def _read_text(path: Path) -> str:
    try:
        return path.read_bytes().decode("utf-8", "replace").replace("\x00", " ").strip()
    except OSError:
        return ""


def _read_compatible(path: Path | None = None) -> str:
    target = DEVICE_TREE_COMPATIBLE if path is None else path
    try:
        return target.read_bytes().decode("ascii", "replace")
    except OSError:
        return ""


def has_nvidia(compatible: str) -> bool:
    """Jetson or a discrete card, without importing ORT in the gateway."""
    return bool(_NVIDIA_RE.search(compatible) or NV_TEGRA_RELEASE.is_file() or NVIDIA_DEVICE.exists())


def huixi_target(compatible: str) -> str | None:
    """Only a complete R1 device-tree identifier can select a project REF."""
    if any(tag.lower() in ("hx,r1", "huixi,r1") for tag in compatible.split("\0")):
        return "huixi-r1"
    return None


def rdk_target(compatible: str) -> str | None:
    """Match the board, never the available project files. S100P also reports SoC S100."""
    # RDK Model Zoo target aliases: D-Robotics/rdk_model_zoo docs/release/platforms.json.
    soc = _read_text(BOARD_INFO / "soc_name").lower()
    variant = _read_text(BOARD_INFO / "board_type").lower()
    model = _read_text(DEVICE_TREE_MODEL).lower()
    tags = compatible.lower()
    if re.search(r"(?<![a-z0-9])(?:s100p|s600)(?![a-z0-9])", " ".join((variant, model, tags))):
        return None
    if soc and soc != "(null)":
        return {"x5": "rdk-x5", "s100": "rdk-s100"}.get(soc)
    legacy = _read_text(SOC_INFO_NAME).lower()
    if legacy and legacy != "(null)":
        return "rdk-x5" if legacy in ("x5u", "x5h", "x5m") else None
    # Accept exact board tags in older device trees, never prefix-match a different chip.
    names = set(re.findall(r"(?:^|\x00)(?:d-robotics|horizon|hobot),(?:rdk[-_])?(x5|s100)(?=\x00|$)", tags))
    match = re.fullmatch(r"(?:d-robotics )?rdk (x5|s100)(?: v[0-9.p]+)?", model)
    if match:
        names.add(match[1])
    return "rdk-" + names.pop() if len(names) == 1 else None


def _has_module(name: str) -> bool:
    try:
        return importlib.util.find_spec(name) is not None
    except (ImportError, ValueError):
        return False


def _package_version(*names: str) -> str | None:
    for name in names:
        try:
            ver = importlib.metadata.version(name)
        except importlib.metadata.PackageNotFoundError:
            continue
        if isinstance(ver, str) and ver.strip():
            return ver.strip()
    return None


def _group_entry_points(group: str = BACKEND_ENTRY_POINT_GROUP) -> list[Any]:
    try:
        return list(importlib.metadata.entry_points(group=group))
    except TypeError:  # Python 3.8 and 3.9 return a mapping keyed by group.
        return list(importlib.metadata.entry_points().get(group, ()))


def _is_omo_entry(ep: Any) -> bool:
    dist = getattr(ep, "dist", None)
    if getattr(dist, "name", None) in ("onboard-magic-os", "omo"):
        return True
    value = getattr(ep, "value", None)
    return isinstance(value, str) and value.startswith("omo.")


def _has_entry_point(name: str, group: str = BACKEND_ENTRY_POINT_GROUP) -> bool:
    return any(
        getattr(ep, "name", None) == name and not _is_omo_entry(ep)
        for ep in _group_entry_points(group)
    )


def _ort_providers() -> set[str]:
    try:
        import onnxruntime as ort

        return set(ort.get_available_providers())
    except Exception:
        return set()


def _entry(
    accelerator_id: str,
    label: str,
    installed: bool,
    *,
    online_install: bool,
    version: str | None = None,
) -> dict[str, Any]:
    item: dict[str, Any] = {
        "id": accelerator_id,
        "label": label,
        "installed": bool(installed),
        "online_install": bool(online_install),
    }
    if version:
        item["version"] = version
    return item


def detect_accelerators(
    *,
    compatible_path: Path | None = None,
    machine: str | None = None,
    python_version: tuple[int, ...] | None = None,
    ort_providers: Collection[str] | None = None,
    npu_dir: Path | None = None,
) -> list[dict[str, Any]]:
    """Probe the host and return matching entries for ``capabilities.upgrade.accelerators[]``.

    Supports the 7 initial edge platforms: ``rknn``, ``bpu``, ``tensorrt``,
    ``openvino``, ``qnn``, ``cann``, and ``huixi``.
    """
    compat = _read_compatible(compatible_path)
    arch = platform.machine() if machine is None else machine
    py = tuple(sys.version_info[:2]) if python_version is None else tuple(python_version[:2])
    home = npu_home() if npu_dir is None else npu_dir
    providers_cache: set[str] | None = set(ort_providers) if ort_providers is not None else None

    def providers() -> set[str]:
        nonlocal providers_cache
        if providers_cache is None:
            providers_cache = _ort_providers()
        return providers_cache

    found: list[dict[str, Any]] = []

    # 1. Rockchip RKNN (aarch64, Python <= 3.12)
    rk_match = _ROCKCHIP_RE.search(compat)
    if rk_match and arch == "aarch64" and py <= (3, 12):
        rknn_version = _read_text(home / "version") or None
        installed = bool(rknn_version) or _has_module("rknnlite") or _has_entry_point("rknn")
        found.append(_entry(
            "rknn",
            f"Rockchip RKNN ({rk_match[1].upper()})",
            installed,
            online_install=True,
            version=rknn_version,
        ))

    # 2. D-Robotics / Horizon RDK BPU
    if _BPU_RE.search(compat) or (compatible_path is None and rdk_target(compat)):
        installed = _has_module("hbm_runtime") or _has_entry_point("bpu")
        found.append(_entry(
            "bpu",
            "D-Robotics RDK BPU",
            installed,
            online_install=False,
            version=_package_version("hbm_runtime", "hbm-runtime"),
        ))

    # 3. NVIDIA TensorRT (Jetson or discrete NVIDIA GPU)
    if has_nvidia(compat):
        installed = (
            "TensorrtExecutionProvider" in providers()
            or _has_module("tensorrt")
            or _has_entry_point("tensorrt")
        )
        found.append(_entry(
            "tensorrt",
            "NVIDIA TensorRT",
            installed,
            online_install=True,
            version=_package_version("tensorrt", "onnxruntime-gpu"),
        ))

    # 4. Intel OpenVINO (x86_64 GenuineIntel)
    if arch == "x86_64" and "GenuineIntel" in _read_text(CPUINFO):
        installed = (
            "OpenVINOExecutionProvider" in providers()
            or _has_module("openvino")
            or _has_entry_point("openvino")
        )
        found.append(_entry(
            "openvino",
            "Intel OpenVINO",
            installed,
            online_install=True,
            version=_package_version("openvino", "onnxruntime-openvino"),
        ))

    # 5. Qualcomm QNN
    if _QCOM_RE.search(compat):
        installed = "QNNExecutionProvider" in providers() or _has_entry_point("qnn")
        found.append(_entry(
            "qnn",
            "Qualcomm QNN",
            installed,
            online_install=True,
            version=_package_version("onnxruntime-qnn"),
        ))

    # 6. Huawei Ascend CANN
    if ASCEND_DEVICE.exists() or ASCEND_DIR.is_dir() or _ASCEND_RE.search(compat):
        installed = (
            "CANNExecutionProvider" in providers()
            or _has_module("acl")
            or _has_entry_point("cann")
        )
        found.append(_entry(
            "cann",
            "Huawei Ascend CANN",
            installed,
            online_install=False,
            version=_package_version("onnxruntime-cann"),
        ))

    # 7. Huixi R1 RPU or a generic Huixi runtime
    r1 = huixi_target(compat)
    if r1 or _HUIXI_RE.search(compat) or HUIXI_DEVICE.exists() or HUIXI_DIR.is_dir():
        found.append(_entry(
            "huixi",
            "Huixi R1 RPU" if r1 else "Huixi NPU",
            _has_entry_point("huixi"),
            online_install=False,
            version=_package_version("omo-huixi-r1") if r1 else None,
        ))

    return found


def detect_board_name(
    *,
    compatible_path: Path | None = None,
    model_path: Path | None = None,
    dmi_path: Path | None = None,
    machine: str | None = None,
    python_version: tuple[int, ...] | None = None,
) -> str | None:
    """Return a human-readable board/hardware name, or ``None`` if unknown."""
    model = _read_text(DEVICE_TREE_MODEL if model_path is None else model_path)
    if model:
        return model
    dmi = _read_text(DMI_PRODUCT_NAME if dmi_path is None else dmi_path)
    if dmi and dmi.lower() not in _GENERIC_DMI_NAMES:
        return dmi
    detected = detect_accelerators(
        compatible_path=compatible_path,
        machine=machine,
        python_version=python_version,
        ort_providers=(),
    )
    if detected:
        return detected[0]["label"]
    return None
