"""Orin-only compatibility shim for the AS2W AnyMotion10 verify/adapter code.

The Orin image has no Python onnxruntime module (python3.8, numpy 1.17.4).
This shim implements the tiny onnxruntime API surface used by am10.py on top
of the already present r03 `libfsm_ort.so` native ORT adapter (ORT 1.22.0),
and back-ports pathlib.Path.is_relative_to for Python 3.8.

It is placed OUTSIDE the delivered package (so SHA256SUMS stays untouched)
and activated by putting this directory first in PYTHONPATH.
"""
import ctypes as ct
from pathlib import Path

import numpy as np

__version__ = '1.22.0+orin-libfsm-ort-shim'

_LIB = __import__('os').environ.get(
    'AM10_ORT_LIB', str(Path.home() / 'as2w_r08_fsm_20261230' / 'libfsm_ort.so'))
lib = ct.CDLL(_LIB)
lib.load_net.argtypes = [ct.c_char_p, ct.c_char_p, ct.c_char_p, ct.c_size_t]
lib.load_net.restype = ct.c_void_p
lib.free_net.argtypes = [ct.c_void_p]
lib.infer.argtypes = [ct.c_void_p, ct.c_void_p, ct.c_size_t, ct.c_void_p, ct.c_size_t]
lib.infer.restype = ct.c_int

if not hasattr(Path, 'is_relative_to'):
    def _is_relative_to(self, other):
        try:
            Path(self).resolve().relative_to(Path(other).resolve())
            return True
        except ValueError:
            return False
    Path.is_relative_to = _is_relative_to


class ExecutionMode:
    ORT_SEQUENTIAL = 0
    ORT_PARALLEL = 1


class SessionOptions:
    def __init__(self):
        self.intra_op_num_threads = 1
        self.inter_op_num_threads = 1
        self.execution_mode = ExecutionMode.ORT_SEQUENTIAL
        self.log_severity_level = 3


class _Node:
    def __init__(self, name, shape):
        self.name = name
        self.shape = list(shape)
        self.type = 'tensor(float)'


class InferenceSession:
    """Only (obs_hist[1,10,60], goal[1,470]) -> action[1,16] is supported."""
    def __init__(self, path, sess_options=None, providers=None):
        # am10.py passes the model FILE CONTENT (bytes) from checked(); real
        # onnxruntime accepts both a path and bytes.  libfsm_ort wants a path,
        # so spill the bytes to a temp file just for the load and unlink it.
        tempname = None
        if isinstance(path, (bytes, bytearray)):
            import os, tempfile
            fd, tempname = tempfile.mkstemp(suffix='.onnx', prefix='am10_')
            with os.fdopen(fd, 'wb') as fh:
                fh.write(path)
            p = tempname
        else:
            p = str(path)
        try:
            self._handle = lib.load_net(p.encode('utf-8'), b'obs_hist,goal', b'action', 1070)
        finally:
            if tempname is not None:
                try:
                    os.unlink(tempname)
                except OSError:
                    pass
        if not self._handle:
            raise RuntimeError('libfsm_ort load_net failed: ' + p)
        self._inputs = [_Node('obs_hist', [1, 10, 60]), _Node('goal', [1, 470])]
        self._outputs = [_Node('action', [1, 16])]

    def get_inputs(self):
        return self._inputs

    def get_outputs(self):
        return self._outputs

    def run(self, output_names, feed):
        if list(output_names) != ['action']:
            raise ValueError('only action is produced')
        hist = np.asarray(feed['obs_hist'], dtype=np.float32)
        goal = np.asarray(feed['goal'], dtype=np.float32)
        src = np.ascontiguousarray(np.concatenate([hist.reshape(-1), goal.reshape(-1)]))
        if src.size != 1070:
            raise ValueError('input width')
        out = np.empty(16, np.float32)
        rc = lib.infer(self._handle, src.ctypes.data, src.size, out.ctypes.data, out.size)
        if rc != 0:
            raise RuntimeError('libfsm_ort infer rc=%d' % rc)
        return [out.reshape(1, 16)]

    def __del__(self):
        h = getattr(self, '_handle', None)
        if h:
            try:
                lib.free_net(h)
            except Exception:
                pass
            self._handle = None
