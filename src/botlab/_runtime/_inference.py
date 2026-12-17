"""Controller-side model configuration shared by model nodes and Model.predict."""

import os
import re


def controller_inference_info(*, available=None, selections=None):
    """Requested policy only. Each loaded model reports the actual ORT session.

    Do not probe ORT at gateway startup unless the operator pinned a provider.
    A board override is a local process setting, never a deployment parameter.
    """
    provider = os.environ.get("OMO_ORT_PROVIDER", "auto")
    info = {"provider": provider}
    if selections is None and os.environ.get("OMO_ACCELERATORS"):
        from omo.acceleration.runtime import selected
        selections = selected()
    if selections:
        info["accelerators"] = [
            {"onnx_sha256": key, "backend": item.spec["backend"]} for key, item in selections.items()
        ]
    cpu_opt = os.environ.get("OMO_ORT_CPU_OPT", "0")
    if cpu_opt not in ("0", "1"):
        raise ValueError("OMO_ORT_CPU_OPT must be 0 or 1")
    if cpu_opt == "1":
        info["cpu_optimized"] = True
    threads = os.environ.get("OMO_ORT_THREADS")
    if threads is not None:
        if not re.fullmatch(r"[1-9][0-9]?", threads) or int(threads) > 64:
            raise ValueError("OMO_ORT_THREADS must be an integer between 1 and 64")
        info["intra_op_threads"] = int(threads)
    if provider != "auto":
        if available is None:
            try:
                import onnxruntime
            except ImportError as exc:
                raise ValueError("OMO_ORT_PROVIDER requires onnxruntime on the controller") from exc
            available = onnxruntime.get_available_providers()
        if provider not in available:
            raise ValueError(
                f"OMO_ORT_PROVIDER={provider!r} is unavailable. Installed providers: {', '.join(available)}"
            )
    return info
