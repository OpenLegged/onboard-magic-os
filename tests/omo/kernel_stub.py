"""A stand-in for the compiled omo._native of releases made before the kernel was dropped.

The installer's rollback check only needs an extension module that exposes the old kernel's method
names, so one is compiled here from a few lines of C, with the interpreter's own headers.
"""
from __future__ import annotations

import shutil
import subprocess
import sys
import sysconfig
from pathlib import Path

import pytest

METHODS = ("run_graph", "affine", "vector_math", "clamp", "finite_column", "float_column", "valid_indices",
           "encode_json", "decode_json", "decode_envelope", "pd_columns", "mux", "position_pd",
           "fill_observations", "observation_unchanged", "finite_coordinates", "Plan", "joint_command",
           "joint_state")

SOURCE = """
#include <Python.h>
static PyObject* none(PyObject*, PyObject*) { Py_RETURN_NONE; }
static PyMethodDef methods[] = {
%s
    {nullptr, nullptr, 0, nullptr}
};
static PyModuleDef module = {PyModuleDef_HEAD_INIT, "_native", nullptr, -1, methods};
PyMODINIT_FUNC PyInit__native() { return PyModule_Create(&module); }
"""


def build_stub(directory: Path) -> Path:
    compiler = shutil.which("c++")
    include = Path(sysconfig.get_path("include"))
    if not compiler or not (include / "Python.h").is_file() or sys.platform == "win32":
        pytest.skip("a C++ compiler and Python.h are needed to stand in for the retired kernel")
    source = directory / "_native_stub.cpp"
    source.write_text(SOURCE % "\n".join(f'    {{"{name}", none, METH_VARARGS, ""}},' for name in METHODS))
    target = directory / ("_native" + sysconfig.get_config_var("EXT_SUFFIX"))
    subprocess.run([compiler, "-std=c++17", "-shared", "-fPIC", "-I", str(include),
                    "-I", sysconfig.get_path("platinclude"), str(source), "-o", str(target)], check=True)
    return target
