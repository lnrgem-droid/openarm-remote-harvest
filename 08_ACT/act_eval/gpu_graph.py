"""Fixed-shape ONNX GPU worker on JetPack's system Python. Binary frames over stdio."""
import ctypes
from contextlib import ExitStack
import os
from pathlib import Path
import sys

import numpy as np


def serve(path,fd):
    import mmap
    import onnxruntime as ort

    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    options.inter_op_num_threads = 1
    provider = os.environ.get("OPENARM_ACT_GPU_PROVIDER", "CUDAExecutionProvider")
    registered = os.environ.get("OPENARM_ACT_GPU_IO")=="registered"
    providers = [(provider, {"trt_fp16_enable": True, "trt_engine_cache_enable": True,
                             "trt_engine_cache_path": str(path.parent / (path.stem+".trt"))})] if provider == "TensorrtExecutionProvider" else [provider]
    if provider not in ("CUDAExecutionProvider","TensorrtExecutionProvider"):
        raise ValueError("unsupported GPU provider")
    session = ort.InferenceSession(str(path), sess_options=options,
                                   providers=providers)
    if session.get_providers()[0] != provider:
        raise RuntimeError("JetPack CUDA provider unavailable")
    session.disable_fallback()
    inputs = session.get_inputs()
    if [i.shape for i in inputs] != [[16], *([[480, 640, 3]] * 3)]:
        raise ValueError("unexpected graph input shapes")
    sizes = [64, 921600, 921600, 921600]
    out = sys.stdout.buffer
    shared=mmap.mmap(fd,0,access=mmap.ACCESS_WRITE if registered else mmap.ACCESS_READ)
    offset=0
    feed={}
    for index,(size,meta) in enumerate(zip(sizes,inputs)):
        feed[meta.name]=np.ndarray(meta.shape,dtype=np.float32 if index==0 else np.uint8,buffer=shared,offset=offset)
        offset+=size
    with ExitStack() as cleanup:
        if registered:
            if provider!="TensorrtExecutionProvider":
                raise ValueError("registered inputs require TensorRT")
            # The parent writes the next frame only after receiving the result.
            cuda=ctypes.CDLL("libcudart.so.12")
            base=ctypes.c_void_p(feed[inputs[0].name].ctypes.data)
            code=cuda.cudaHostRegister(base,ctypes.c_size_t(len(shared)),ctypes.c_uint(2))
            if code:raise RuntimeError(f"cudaHostRegister failed ({code})")
            cleanup.callback(cuda.cudaHostUnregister,base)
            device=ctypes.c_void_p()
            code=cuda.cudaHostGetDevicePointer(ctypes.byref(device),base,0)
            if code or not device.value:raise RuntimeError(f"cudaHostGetDevicePointer failed ({code})")
            binding=session.io_binding()
            for name, view in feed.items():
                binding.bind_input(name,"cuda",0,view.dtype,view.shape,device.value+view.ctypes.data-base.value)
            actions=np.empty((100,16),dtype=np.float32)
            binding.bind_output("actions","cpu",0,actions.dtype,actions.shape,actions.ctypes.data)
        out.write(b"READY\n")
        out.flush()
        while True:
            request=sys.stdin.buffer.read(1)
            if not request:return
            if request!=b"P":raise ValueError("invalid inference request")
            if registered:
                session.run_with_iobinding(binding)
                binding.synchronize_outputs()
            else:
                actions, = session.run(None, feed)
            if actions.shape != (100, 16) or actions.dtype != np.float32 or not np.isfinite(actions).all():
                raise ValueError("invalid action output")
            out.write(actions.tobytes())
            out.flush()


if __name__ == "__main__":
    serve(Path(sys.argv[1]),int(sys.argv[2]))
