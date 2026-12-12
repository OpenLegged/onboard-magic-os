"""Onboard Magic OS. ROS is only imported by nodes at the system boundaries."""

from __future__ import annotations

from ._errors import AuthorityError, ManifestError, OmoError
from ._version import __version__

__all__ = ["AuthorityError", "ManifestError", "OmoError", "__version__"]
