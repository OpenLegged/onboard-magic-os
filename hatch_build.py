"""Build the required kernel for the interpreter that will run OMO."""
from __future__ import annotations

import os
import runpy
import tempfile
from pathlib import Path

from hatchling.builders.hooks.plugin.interface import BuildHookInterface


class NativeKernelHook(BuildHookInterface):
    def initialize(self, version, build_data):
        if version == "standard" and os.environ.get("OMO_BOARD_BUNDLE") == "1":
            # Only the offline installer can build for a different board/ABI.
            # It compiles and verifies the kernel before activating the release.
            return

        build = runpy.run_path(str(Path(self.root) / "src/omo/_build_native.py"))["build"]
        if version == "editable":
            build()
            return

        # Do not pick up (or replace) any .so in the developer's checkout.
        self._stage = tempfile.TemporaryDirectory()
        kernel = build(output_dir=Path(self._stage.name))
        build_data["force_include"][str(kernel)] = f"omo/{kernel.name}"
        build_data["pure_python"] = False
        build_data["infer_tag"] = True

    def finalize(self, version, build_data, artifact_path):
        if hasattr(self, "_stage"):
            self._stage.cleanup()
