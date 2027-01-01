"""Fixed-shape TensorRT 10 runtime for the detector's three output heads."""
import ctypes as C
from ctypes.util import find_library
from pathlib import Path
import numpy as np
import tensorrt as trt


class TensorRTHeads:
    def __init__(self, path, input_shape=None):
        self.log = trt.Logger(trt.Logger.WARNING)
        self.runtime = trt.Runtime(self.log)
        self.engine = self.runtime.deserialize_cuda_engine(Path(path).read_bytes())
        if self.engine is None:
            raise RuntimeError(f"Cannot deserialize TensorRT engine {path}")
        self.context = self.engine.create_execution_context()
        self.cuda = C.CDLL(find_library("cudart") or "libcudart.so")
        self.cuda.cudaMemcpyAsync.argtypes = (C.c_void_p,C.c_void_p,C.c_size_t,C.c_int,C.c_void_p)
        self.cuda.cudaMalloc.argtypes = (C.POINTER(C.c_void_p),C.c_size_t)
        self.cuda.cudaFree.argtypes = (C.c_void_p,)
        self.cuda.cudaStreamCreate.argtypes = (C.POINTER(C.c_void_p),)
        self.cuda.cudaStreamSynchronize.argtypes = (C.c_void_p,)
        self.cuda.cudaStreamDestroy.argtypes = (C.c_void_p,)
        self.stream = C.c_void_p()
        self.buffers = {}
        self.names = [self.engine.get_tensor_name(i) for i in range(self.engine.num_io_tensors)]
        self.input_name, = [n for n in self.names if self.engine.get_tensor_mode(n) == trt.TensorIOMode.INPUT]
        if input_shape is not None and not self.context.set_input_shape(self.input_name,tuple(input_shape)):
            raise RuntimeError(f"TensorRT rejected input shape {input_shape}")
        self.check(self.cuda.cudaStreamCreate(C.byref(self.stream)))
        try:
            for n in self.names:
                shape = tuple(self.context.get_tensor_shape(n))
                if any(x <= 0 for x in shape):
                    raise ValueError(f"Expected a static engine, got shape {shape}")
                arr = np.empty(shape, dtype=trt.nptype(self.engine.get_tensor_dtype(n)))
                ptr = C.c_void_p()
                self.check(self.cuda.cudaMalloc(C.byref(ptr),arr.nbytes))
                self.buffers[n] = (arr,ptr)
                if not self.context.set_tensor_address(n,ptr.value):
                    raise RuntimeError(f"Cannot bind {n}")
        except BaseException:
            self.close()
            raise

    @staticmethod
    def check(code):
        if code:
            raise RuntimeError(f"CUDA runtime error {code}")

    def setInput(self, blob):
        arr,ptr = self.buffers[self.input_name]
        np.copyto(arr,blob,casting="same_kind")
        self.check(self.cuda.cudaMemcpyAsync(ptr,arr.ctypes.data,arr.nbytes,1,self.stream))

    def forward(self, outputs):
        if not self.context.execute_async_v3(self.stream.value):
            raise RuntimeError("TensorRT inference failed")
        for n in outputs:
            arr,ptr = self.buffers[n]
            self.check(self.cuda.cudaMemcpyAsync(arr.ctypes.data,ptr,arr.nbytes,2,self.stream))
        self.check(self.cuda.cudaStreamSynchronize(self.stream))
        return [self.buffers[n][0] for n in outputs]

    def close(self):
        if self.stream:
            self.cuda.cudaStreamSynchronize(self.stream)
        for _,ptr in self.buffers.values():
            self.cuda.cudaFree(ptr)
        self.buffers.clear()
        if self.stream:
            self.cuda.cudaStreamDestroy(self.stream)
            self.stream = None
