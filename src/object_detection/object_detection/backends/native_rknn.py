"""Rockchip C runtime for Python versions without an RKNNLite wheel."""
import ctypes as c
import os

import numpy as np


class NativeRKNN:
    def __init__(self):
        self.api = c.CDLL('libautorace_rknn.so')
        self.api.model_open.argtypes = [c.POINTER(c.c_uint64), c.c_char_p]
        self.api.model_run.argtypes = [
            c.c_uint64,
            np.ctypeslib.ndpointer(np.uint8, shape=(1, 640, 640, 3), flags='C_CONTIGUOUS'),
            np.ctypeslib.ndpointer(np.float32, shape=(1, 11, 8400), flags='C_CONTIGUOUS'),
        ]
        self.api.model_close.argtypes = [c.c_uint64]
        self.ctx = c.c_uint64()
        self.active = False

    def load_rknn(self, path):
        self.path = os.fsencode(path)
        return 0

    def init_runtime(self):
        code = self.api.model_open(c.byref(self.ctx), self.path)
        self.active = code == 0
        return code

    def inference(self, inputs):
        if not self.active:
            raise RuntimeError('RKNN context is closed')
        output = np.empty((1, 11, 8400), np.float32)
        code = self.api.model_run(self.ctx, inputs[0], output)
        if code:
            raise RuntimeError(f'RKNN inference failed: {code}')
        return [output]

    def release(self):
        if self.active:
            self.api.model_close(self.ctx)
            self.active = False
