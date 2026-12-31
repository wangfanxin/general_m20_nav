# SPDX-License-Identifier: GPL-2.0-or-later
"""Serial host backend for PCT_planner 35cd73f in the offline build process.

The two CUDA atomic reductions become serial min/max. No worker threads.
The map dimensions and Building settings come from the upstream kernel
generator. Only compile the bundled, pinned templates, never user code.
"""
import ctypes
from pathlib import Path
import subprocess
import tempfile
import time

import numpy as np
from numpy import any, asarray, float32, isnan, maximum, nan


class _Host(np.ndarray):
    def get(self):
        return np.asarray(self)


def array(*a, **k):
    return np.array(*a, **k).view(_Host)


def zeros(*a, **k):
    return np.zeros(*a, **k).view(_Host)


def where(*a):
    return np.where(*a).view(_Host)


class cuda:  # The original caller uses these three methods only for timing.
    class Event:
        def record(self):
            self.t = time.perf_counter()

        def synchronize(self):
            pass

    @staticmethod
    def get_elapsed_time(a, b):
        return (b.t-a.t)*1000


class ElementwiseKernel:
    def __init__(self, in_params, out_params, preamble, operation, name):
        self.name = name
        self.args = [slot.split()[-1] for slot in (in_params+','+out_params).split(',')]
        if name == 'tomography_kernel':
            # Only XY and the grid center pass through float16 in the original.
            # Round them in NumPy before entry, not the Z or the rest of the math.
            preamble = preamble.split('__device__ static float atomicMaxFloat')[0]
        self.source = (
            'namespace host_' + name + ' {\n' + preamble + '\n'
            'extern "C" void ' + name + '(int count,' +
            ','.join('float* '+a for a in self.args) + ') {\n'
            '  for (int i=0; i<count; ++i) { [&]() {\n' +
            operation + '\n  }(); }\n}\n}\n'
        )

    def __call__(self, *arrays, size):
        if self.name == 'tomography_kernel':
            points, center, ground, ceiling = arrays
            points = points.copy()
            points[:, :2] = points[:, :2].astype(np.float16)
            center = center.astype(np.float16).astype(np.float32)
            arrays = points, center, ground, ceiling
        self.fn(size, *arrays)


def compile_host(tomogram):
    kernels = (tomogram.tomography_kernel, tomogram.trav_kernel, tomogram.inflation_kernel)
    cpp = """
#include <algorithm>
#include <cmath>
#define __device__ inline
using U = float;
using float16 = float;
using std::max;
using std::round;
static void atomicMaxFloat(float* p, float v) { *p = std::max(*p,v); }
static void atomicMinFloat(float* p, float v) { *p = std::min(*p,v); }
""" + '\n'.join(k.source for k in kernels)
    with tempfile.TemporaryDirectory(prefix='pct-cpu-') as d:
        shared = Path(d)/'pct.so'
        subprocess.run(['g++', '-std=c++17', '-ffp-contract=off', '-O3', '-shared',
                        '-fPIC', '-x', 'c++', '-', '-o', str(shared)],
                       input=cpp, text=True, check=True, timeout=120)
        lib = ctypes.CDLL(str(shared))
        for k in kernels:
            k.fn = getattr(lib, k.name)
            buf = np.ctypeslib.ndpointer(dtype=np.float32, flags=('C_CONTIGUOUS', 'ALIGNED'))
            k.fn.argtypes = [ctypes.c_int]+[buf]*len(k.args)
            k.fn.restype = None
