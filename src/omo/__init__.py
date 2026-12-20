"""Onboard Magic OS. ROS is only imported by nodes at the system boundaries."""

from __future__ import annotations

from botlab.inference import configure_inference

from ._errors import AuthorityError, ManifestError, OmoError
from ._version import __version__
from .acceleration.runtime import AcceleratorSession, open_selected, selected

# The host owns backend selection and passes each controller its resolved thread count.
configure_inference(prefix="OMO", selected=selected, open_selected=open_selected,
                    session_type=AcceleratorSession)

__all__ = ["AuthorityError", "ManifestError", "OmoError", "__version__"]
