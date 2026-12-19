"""Fixed shape TensorRT 10 backend. All CUDA operations run on the inference thread."""
import ctypes as ct
from pathlib import Path
import numpy as np

SHAPES = {'depth': (1, 1, 96, 160), 'obs': (1, 9, 3, 5),
          'endstate': (1, 9, 3, 5), 'score': (1, 3, 5)}


def cuda_runtime():
    try:
        return ct.CDLL('libcudart.so.12')
    except OSError:
        return ct.CDLL('/usr/local/cuda-12.6/targets/aarch64-linux/lib/libcudart.so.12')


class Engine:
    backend = 'TensorRT'

    def __init__(self, path, reference):
        import tensorrt as trt
        self.cuda = cuda_runtime()
        self.logger = trt.Logger(trt.Logger.WARNING)
        self.runtime = trt.Runtime(self.logger)
        self.engine = self.runtime.deserialize_cuda_engine(Path(path).read_bytes())
        if not self.engine or self.engine.num_io_tensors != len(SHAPES):
            raise RuntimeError('Rebuild the FrontArc engine on this Jetson')
        self.context = self.engine.create_execution_context()
        if self.context is None:
            raise RuntimeError('No TensorRT execution context; check free GPU memory')
        self.stream = ct.c_void_p()
        self.call('cudaStreamCreate', ct.byref(self.stream))
        self.device = {}
        self.host = {}
        for name, shape in SHAPES.items():
            mode = trt.TensorIOMode.INPUT if name in ('depth', 'obs') else trt.TensorIOMode.OUTPUT
            if (self.engine.get_tensor_mode(name) != mode or
                    tuple(self.engine.get_tensor_shape(name)) != shape or
                    self.engine.get_tensor_dtype(name) != trt.float32):
                raise ValueError(f'Unexpected engine tensor: {name}')
            array = np.empty(shape, dtype=np.float32)
            ptr = ct.c_void_p()
            self.call('cudaMalloc', ct.byref(ptr), ct.c_size_t(array.nbytes))
            self.device[name] = ptr
            self.host[name] = array
            if not self.context.set_tensor_address(name, ptr.value):
                raise RuntimeError(f'Failed to bind {name}')
        with np.load(reference) as sample:
            outputs = self(sample['depth'], sample['obs'])
            for key, actual in zip(('endstate', 'score'), outputs):
                np.testing.assert_allclose(actual, sample[key], atol=0.003, rtol=0.003,
                                           equal_nan=False, err_msg='Engine self-test failed')

    def call(self, name, *args):
        status = getattr(self.cuda, name)(*args)
        if status:
            raise RuntimeError(f'{name}: CUDA error {status}')

    def __call__(self, depth, obs):
        for name, value in [('depth', depth), ('obs', obs)]:
            array = self.host[name]
            if value.shape != array.shape or value.dtype != np.float32:
                raise ValueError(f'Invalid input {name}')
            np.copyto(array, value)
            self.call('cudaMemcpyAsync', self.device[name], ct.c_void_p(array.ctypes.data),
                      ct.c_size_t(array.nbytes), 1, self.stream)  # host -> device
        if not self.context.execute_async_v3(self.stream.value):
            raise RuntimeError('TensorRT execution failed')
        for name in ('endstate', 'score'):
            array = self.host[name]
            self.call('cudaMemcpyAsync', ct.c_void_p(array.ctypes.data), self.device[name],
                      ct.c_size_t(array.nbytes), 2, self.stream)  # device -> host
        self.call('cudaStreamSynchronize', self.stream)
        return self.host['endstate'].copy(), self.host['score'].copy()

    def close(self):
        for ptr in self.device.values():
            self.call('cudaFree', ptr)
        self.call('cudaStreamDestroy', self.stream)
