"""Onboard Magic OS — the device-side runtime core.

The core knows no robot model. Everything model-specific — message layout,
joint order, gains, how control authority is taken and handed back — belongs
to an adapter package. The core only:

- reads and validates adapter manifests (:mod:`omo.adapter`);
- takes and returns control authority on the adapter's behalf
  (:mod:`omo.authority`).

Nothing here imports ROS 2; ROS nodes live at the component boundaries.
"""

from __future__ import annotations

from ._errors import AuthorityError, ManifestError, OmoError

__all__ = ["AuthorityError", "ManifestError", "OmoError"]
