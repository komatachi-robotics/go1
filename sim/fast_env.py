"""Python view of the parallel simulator in sim/fast. Build it with `make fast-sim`."""
import ctypes as C
import os
from pathlib import Path
import numpy as np
import mujoco  # noqa: F401  loads the MuJoCo library before ours

ROOT = Path(__file__).resolve().parents[1]
CMD = 6


class Config(C.Structure):
    _fields_ = [("random", C.c_double), ("speed", C.c_double), ("fixed", C.c_int), ("cmd", C.c_double * CMD), ("task", C.c_int), ("help", C.c_double)]


class Go1:
    """`n` robots. Arrays returned by step() are reused by the next step."""

    def __init__(self, n, threads=6, seed=1, random=1., speed=1., cmd=None, task="walk"):
        self.task = ("walk", "jump", "rise", "rough", "two", "diag").index(task)
        ext = "dylib" if os.uname().sysname == "Darwin" else "so"
        lib = self.lib = C.CDLL(str(ROOT / f"target/fast/release/libgo1_fast_sim.{ext}"))
        lib.go1_new.restype = C.c_void_p
        lib.go1_new.argtypes = [C.c_char_p, C.c_int, C.c_int, C.c_uint64, C.POINTER(Config), C.c_char_p]
        for f, k in [("go1_reset", 2), ("go1_step", 7)]:
            getattr(lib, f).argtypes = [C.c_void_p] * (k + 1)
        lib.go1_free.argtypes = [C.c_void_p]
        lib.go1_config.argtypes = [C.c_void_p, C.POINTER(Config)]
        lib.go1_pose.argtypes = [C.c_void_p, C.c_int, C.c_void_p]
        sizes = (C.c_int * 4)()
        lib.go1_sizes(sizes)
        self.n, (self.obs_n, self.priv_n, self.act_n, self.terms_n) = n, sizes
        err = C.create_string_buffer(512)
        scene = Path(os.environ["MENAGERIE"]) / "scene.xml"
        self.cfg = self.config(random, speed, cmd)
        self.h = lib.go1_new(str(scene).encode(), n, threads, seed, C.byref(self.cfg), err)
        if not self.h:
            raise RuntimeError(err.value.decode())
        f = lambda k: np.zeros((n, k), np.float32)
        self.obs, self.priv, self.last, self.terms = f(self.obs_n), f(self.priv_n), f(self.priv_n), f(self.terms_n)
        self.rew, self.done = np.zeros(n, np.float32), np.zeros(n, np.uint8)

    def config(self, random, speed, cmd=None, help=0.):
        return Config(random, speed, cmd is not None, (C.c_double * CMD)(*(cmd if cmd is not None else [0.] * CMD)), self.task, help)

    def set(self, random, speed, cmd=None, help=0.):
        self.cfg = self.config(random, speed, cmd, help)
        self.lib.go1_config(self.h, C.byref(self.cfg))

    def reset(self):
        self.lib.go1_reset(self.h, self.obs.ctypes.data, self.priv.ctypes.data)
        return self.obs, self.priv

    def step(self, act):
        act = np.ascontiguousarray(act, np.float32)
        assert act.shape == (self.n, self.act_n)
        self.lib.go1_step(self.h, act.ctypes.data, *[a.ctypes.data for a in
                          (self.obs, self.priv, self.last, self.rew, self.done, self.terms)])
        return self.obs, self.priv, self.rew, self.done

    def pose(self, i=0):
        out = np.zeros(13)
        self.lib.go1_pose(self.h, i, out.ctypes.data)
        return out

    def close(self):
        if self.h:
            self.lib.go1_free(self.h)
            self.h = None
