"""Controller acceleration options and preparation for standalone runs."""

import json
import os
import sys
from contextlib import contextmanager
from pathlib import Path

from .._errors import OmoError
from ..affinity import controller_cpus, placement


def _command(args):
    from .prepare import bundle, prepare, verify

    try:
        options = json.loads(getattr(args, "options", "{}"))
        if not isinstance(options, dict):
            raise ValueError("--options must be a JSON object")
        if args.action == "prepare":
            result = prepare(args.model, args.out, backend=args.backend, quant=args.quant,
                             calibration=args.calibration, options=options)
        elif args.action == "bundle":
            result = bundle(args.model, args.out, artifact=args.artifact, samples=args.samples)
        else:
            result = verify(args.model, args.artifact, samples=args.samples, options=options,
                            min_cosine=args.min_cosine, max_relative_error=args.max_relative_error)
    except Exception as exc:
        raise OmoError(f"Cannot {args.action} {args.model}: {exc}") from exc
    print(json.dumps(result, indent=2))
    return 0


def register(commands):
    accel = commands.add_parser("accelerate", help="prepare, package or check a controller model for a board")
    actions = accel.add_subparsers(dest="action", required=True)
    build = actions.add_parser("prepare", help="compile one ONNX model on the build host")
    build.add_argument("--backend", required=True, help="rknn, bpu or an installed compiler plugin")
    build.add_argument("--out", type=Path, required=True, help="directory for the portable artifact")
    build.add_argument("--quant", help="precision (default: fp16 for RKNN, int8 for BPU)")
    build.add_argument("--calibration", type=Path, help="NPZ with named float32 inputs for INT8")
    pack = actions.add_parser("bundle", help="package a compiled BPU or RPU model for board verification")
    pack.add_argument("--artifact", type=Path, required=True,
                      help="compiled RDK X5 .bin, RDK S100 .hbm or Huixi R1 .ref file")
    pack.add_argument("--out", type=Path, required=True,
                      help="empty rdk-x5, rdk-s100 or huixi-r1 directory, or a model subdirectory inside it")
    check = actions.add_parser("verify", help="compare one artifact against CPU ONNX on the board")
    check.add_argument("--artifact", type=Path, required=True, help="prepared model directory")
    check.add_argument("--min-cosine", type=float, default=0.99)
    check.add_argument("--max-relative-error", type=float, default=0.10)
    for command in (pack, check):
        command.add_argument("--samples", type=Path, required=True, help="representative NPZ validation inputs")
    for command in (build, check):
        command.add_argument("--options", default="{}", help="compiler (prepare) or driver (verify) JSON options")
    for command in (build, pack, check):
        command.add_argument("model", type=Path, help="original ONNX file")
        command.set_defaults(func=_command)


def add_selection(parser):
    switches = parser.add_mutually_exclusive_group()
    switches.add_argument("--accelerator", dest="accelerators", action="append", type=Path,
                          metavar="DIR", help="use this verified board artifact (repeat for more models)")
    switches.add_argument("--no-accelerators", dest="accelerators", action="store_const", const=[],
                          help="force ordinary ONNX Runtime CPU execution for this run")


@contextmanager
def selection(folders, *, host_project=None, sim_project=None):
    """Carry host settings through ROS re-exec and isolated controller launches."""
    overrides = {}
    cpus = None
    project = host_project if host_project is not None else sim_project
    backend = None
    if folders is not None:
        paths = [str(folder.expanduser().resolve()) for folder in folders]
        if any(os.pathsep in path for path in paths):
            raise OmoError(f"Accelerator paths cannot contain {os.pathsep!r}")
        overrides["OMO_ACCELERATORS"] = os.pathsep.join(paths)
        if not paths:
            overrides.update(OMO_ORT_PROVIDER="CPUExecutionProvider", OMO_ORT_CPU_OPT="0")
    elif project is not None:
        from . import auto

        backend = auto.project_backend()
    if host_project is not None or backend:
        from ..adapter.manifest import MANIFEST_PATH, project_settings

        settings = project_settings(Path(project) / MANIFEST_PATH)
        if host_project is not None:
            cpus, note = controller_cpus(settings.cpu_affinity)
            # The console is no run log: the default is said where it had something to place.
            if note and (cpus or settings.cpu_affinity != "auto"):
                print(note, file=sys.stderr)
        if "OMO_ORT_THREADS" not in os.environ:
            overrides["OMO_ORT_THREADS"] = str(settings.ort_threads)
    old = {name: os.environ.get(name) for name in overrides}
    try:
        os.environ.update(overrides)
        with placement(cpus):
            if backend:
                bindings = auto.bundle_bindings(backend)
                for line in auto.prepare_project(Path(project), ort_threads=settings.ort_threads, bindings=bindings):
                    print(line, file=sys.stderr)
                if bindings is not None:
                    from .runtime import selection_paths

                    old["OMO_ACCELERATORS"] = os.environ.get("OMO_ACCELERATORS")
                    os.environ["OMO_ACCELERATORS"] = selection_paths(bindings)
            yield
    finally:
        for name, value in old.items():
            if value is None:
                os.environ.pop(name, None)
            else:
                os.environ[name] = value
