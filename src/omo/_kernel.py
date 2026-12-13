"""Use one extension for both the control host and the simulation service."""
from importlib import import_module

try:
    native = import_module("._native", __package__)
except ModuleNotFoundError as error:
    # An unbuilt wheel is portable. A broken dependency is an installation error.
    if error.name != f"{__package__}._native":
        raise
    native = None
