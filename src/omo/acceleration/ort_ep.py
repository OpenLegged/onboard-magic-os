"""Thin ONNX Runtime execution-provider adapters for edge accelerators.

Every adapter delegates session creation and execution to ``botlab.inference.OnnxRuntimeBackend``.
ONNX Runtime itself is imported lazily by the SDK backend, so importing OMO adds no new runtime
dependency. A selected provider never silently falls back to CPU: the SDK backend verifies the
active primary provider and raises when the requested execution provider is unavailable.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from typing import Any


class OrtEpBackend:
    """``InferenceBackend`` facade that names a specific ONNX Runtime execution provider."""

    def __init__(
        self,
        *,
        name: str,
        provider: str,
        provider_options: Mapping[str, Any] | None = None,
        fallback_providers: Sequence[str] | None = None,
        **options: Any,
    ) -> None:
        if not isinstance(name, str) or not name.strip():
            raise ValueError("Backend name must be a non-empty string")
        if not isinstance(provider, str) or not provider.strip():
            raise ValueError("ORT provider must be a non-empty string")
        from botlab.inference import OnnxRuntimeBackend

        self.name = name.strip()
        self._provider_options = (
            dict(provider_options) if isinstance(provider_options, Mapping) else provider_options
        )
        self._backend = OnnxRuntimeBackend(
            provider=provider,
            provider_options=provider_options,
            fallback_providers=fallback_providers,
            **options,
        )

    @property
    def provider(self) -> str:
        return self._backend.provider

    @property
    def fallback_providers(self) -> tuple[str, ...]:
        return self._backend.fallback_providers

    @property
    def provider_options(self) -> Mapping[str, Any] | None:
        return self._backend.provider_options

    def describe(self, *, probe_ort: bool = True) -> dict[str, Any]:
        if probe_ort:
            meta = dict(self._backend.describe())
            meta["backend"] = self.name
            return meta
        meta: dict[str, Any] = {
            "backend": self.name,
            "provider": self.provider,
            "formats": [".onnx"],
        }
        if self.provider_options is not None:
            meta["provider_options"] = dict(self.provider_options)
        if self.fallback_providers:
            meta["fallback_providers"] = list(self.fallback_providers)
        return meta

    def open(self, model: Any, options: Mapping[str, Any] | None = None) -> Any:
        session = self._backend.open(model, dict(options) if options else None)
        info = getattr(session, "info", None)
        if isinstance(info, dict):
            info["backend"] = self.name
        return session


def _create(
    name: str,
    provider: str,
    options: Mapping[str, Any],
    fallback_providers: tuple[str, ...],
    provider_options: Mapping[str, Any] | None = None,
) -> OrtEpBackend:
    opts = dict(options)
    opts.pop("name", None)
    opts.setdefault("provider", provider)
    opts.setdefault("fallback_providers", fallback_providers)
    if provider_options is not None:
        opts.setdefault("provider_options", dict(provider_options))
    return OrtEpBackend(name=name, **opts)


def create_cuda_backend(**options: Any) -> OrtEpBackend:
    return _create("cuda", "CUDAExecutionProvider", options, ("CPUExecutionProvider",))


def create_tensorrt_backend(**options: Any) -> OrtEpBackend:
    return _create(
        "tensorrt",
        "TensorrtExecutionProvider",
        options,
        ("CUDAExecutionProvider", "CPUExecutionProvider"),
        {"trt_fp16_enable": True, "trt_engine_cache_enable": True},
    )


def create_openvino_backend(**options: Any) -> OrtEpBackend:
    return _create(
        "openvino",
        "OpenVINOExecutionProvider",
        options,
        ("CPUExecutionProvider",),
    )


def create_qnn_backend(**options: Any) -> OrtEpBackend:
    return _create(
        "qnn",
        "QNNExecutionProvider",
        options,
        ("CPUExecutionProvider",),
    )


def create_cann_backend(**options: Any) -> OrtEpBackend:
    return _create(
        "cann",
        "CANNExecutionProvider",
        options,
        ("CPUExecutionProvider",),
    )


__all__ = [
    "OrtEpBackend",
    "create_cann_backend",
    "create_cuda_backend",
    "create_openvino_backend",
    "create_qnn_backend",
    "create_tensorrt_backend",
]
