"""Admit only flat, deterministic standard ONNX graphs to live-session warmup.

Use the exact bytes retained by ORT, never a re-opened path or a name supplied
by the deployment. The board does not install the ONNX compiler. Only inspect
length-delimited ModelProto.graph, GraphProto.node and NodeProto fields here.
ORT has already parsed the model. Unrecognized layouts are ineligible.
"""
from __future__ import annotations

from botlab.hil.onnx import _varint
from botlab.hil.protocol import HilError

_PURE = frozenset(b"""
    Abs Add And ArgMax ArgMin AveragePool BatchNormalization Cast Ceil Clip
    Concat Constant ConstantOfShape Conv Cos Div Elu Equal Erf Exp Expand Flatten
    Floor Gather GatherElements Gemm Greater GreaterOrEqual Identity InstanceNormalization
    LayerNormalization LeakyRelu Less LessOrEqual Log MatMul Max MaxPool Min Mul
    Neg Not Or Pad Pow Range Reciprocal ReduceMax ReduceMean ReduceMin ReduceSum
    Relu Reshape Round Shape Sigmoid Sin Slice Softmax Softplus Split Sqrt Squeeze
    Sub Tanh Tile Transpose Unsqueeze Where
""".split())


def _messages(data):
    pos = 0
    while pos < len(data):
        tag, pos = _varint(data, pos)
        field, wire = divmod(tag, 8)
        if not field:
            raise ValueError("invalid field")
        if wire == 2:
            size, pos = _varint(data, pos)
            if size > len(data) - pos:
                raise ValueError("truncated message")
            yield field, data[pos:pos + size]
            pos += size
        elif wire == 0:
            _, pos = _varint(data, pos)
        elif wire in (1, 5):
            pos += 8 if wire == 1 else 4
            if pos > len(data):
                raise ValueError("truncated scalar")
        else:
            raise ValueError("unsupported field")


def deterministic(model):
    if not isinstance(model, bytes):
        return False
    graph = None
    try:
        for number, message in _messages(memoryview(model)):
            if number in (20, 25):  # training graphs or local functions
                return False
            if number == 7:
                if graph is not None:
                    return False
                graph = message
        if graph is None:
            return False
        for number, node in _messages(graph):
            if number != 1:
                continue
            operator = None
            for key, value in _messages(node):
                if key == 7 and value:  # non-standard domain
                    return False
                if key == 4:
                    if operator is not None or len(value) > 64:
                        return False
                    operator = bytes(value)
            if operator not in _PURE:
                return False
        return True
    except (HilError, ValueError):
        return False
