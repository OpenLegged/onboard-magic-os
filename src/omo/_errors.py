"""Errors raised by the OMO core. All inherit from :class:`OmoError`."""
from __future__ import annotations


class OmoError(RuntimeError):
    """Base class for errors raised by the OMO core."""


class ManifestError(OmoError):
    """An adapter manifest is unreadable, or does not follow the schema."""


class AuthorityError(OmoError):
    """Control authority could not be proven, or not handed back cleanly."""


class AdapterError(OmoError):
    """An adapter cannot be built, or used, the way it was asked."""


class HostError(OmoError):
    """The control host was asked for something its current state forbids."""
