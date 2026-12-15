"""The control host and simulation service require the same compiled kernel."""
from importlib import import_module
from importlib.machinery import EXTENSION_SUFFIXES

from ._errors import OmoError

try:
    native = import_module("._native", __package__)
except ModuleNotFoundError as error:
    if error.name != f"{__package__}._native":
        raise
    raise OmoError(
        "Missing required OMO C++ kernel (omo._native). Reinstall OMO for this Python "
        "or run 'python -m omo._build_native' in a source checkout."
    ) from error

if not native.__file__.endswith(tuple(EXTENSION_SUFFIXES)):
    raise OmoError("Expected a compiled OMO C++ kernel (omo._native). Reinstall OMO for this Python.")

KERNEL_NAME = "cpp"
