"""A Python graph operation. Callables are bound locally, never loaded from a wire frame."""
import numpy as np

from ..._compat import zip


class PythonComputation:
    uses_frame = True

    def init(self, config, input_dims):
        if not input_dims or len(input_dims) != len(config["inputNames"]) or not all(input_dims):
            raise ValueError("Python computation requires a signal for every input")
        dims = config["outputDims"]
        if not dims or len(dims) != len(config["outputNames"]) or not all(
                type(d) is int and d > 0 for d in dims):
            raise ValueError("invalid Python computation output dimensions")
        self.output_buffers = [np.zeros(d, dtype=np.float32) for d in dims]

    def bind(self, resolve, compute, reset):
        self._resolve, self._run, self._reset = resolve, compute, reset

    def compute(self, inputs, frame):
        outputs = self._resolve(self._run(inputs, frame.dt, frame.time, frame.index))
        for dest, source in zip(self.output_buffers, outputs, strict=True):
            if np.shape(source) != dest.shape:
                raise ValueError("invalid Python computation output size")
            dest[:] = source
            if not np.isfinite(dest).all():
                raise ValueError("invalid Python computation output")

    def reset(self):
        for dest in self.output_buffers:
            dest.fill(0)
        self._resolve(self._reset())


REGISTRY = {"proc-python": PythonComputation}
