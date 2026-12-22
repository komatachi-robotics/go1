"""Export walk-these-ways TorchScript checkpoints to one flat file for go1-policy (no PyTorch needed).
Usage: python3 -I export_wtw.py <run dir> <out.bin>
Format: b"G1PW", u32 layer count, then per layer: u32 out, u32 in, f32 W[out*in] row-major, f32 b[out].
Layers: adaptation module first, then body. All little-endian."""
import sys, zipfile, pickle, struct, json
import numpy as np

def layers(path):
    z = zipfile.ZipFile(path); root = z.namelist()[0].split("/")[0]
    class T:  # stands in for a tensor while unpickling
        def __init__(s, key, shape): s.key, s.shape = key, shape
    def rebuild(storage, offset, size, stride, *a):
        assert offset == 0 and list(stride) == [int(np.prod(size[i+1:])) for i in range(len(size))]
        return T(storage, tuple(size))
    class U(pickle.Unpickler):
        def find_class(s, m, n):
            if n == "_rebuild_tensor_v2": return rebuild
            if n.endswith("Storage"): return n
            return type(n, (), {"__setstate__": lambda self, st: self.__dict__.update(st if isinstance(st, dict) else {"state": st})})
        def persistent_load(s, pid): return pid[2]  # storage key
    obj = U(z.open(f"{root}/data.pkl")).load()
    seq, out = [obj], []
    def walk(m):
        d = m.__dict__
        if "weight" in d: out.append(d); return
        for k in sorted((k for k in d if k.isdigit()), key=int): walk(d[k])
        for v in d.values():
            if hasattr(v, "__dict__") and not isinstance(v, T) and not any(k.isdigit() for k in d): walk(v)
    walk(obj)
    res = []
    for d in out:
        w = np.frombuffer(z.read(f"{root}/data/{d['weight'].key}"), "<f4").reshape(d["weight"].shape)
        b = np.frombuffer(z.read(f"{root}/data/{d['bias'].key}"), "<f4")
        res.append((w, b))
    return res

run, dst = sys.argv[1], sys.argv[2]
ad = layers(f"{run}/checkpoints/adaptation_module_latest.jit")
body = layers(f"{run}/checkpoints/body_latest.jit")
print("adaptation", [w.shape for w, _ in ad]); print("body", [w.shape for w, _ in body])
with open(dst, "wb") as f:
    f.write(b"G1PW" + struct.pack("<I", len(ad) + len(body)))
    for w, b in ad + body:
        f.write(struct.pack("<II", *w.shape)); f.write(w.astype("<f4").tobytes()); f.write(b.astype("<f4").tobytes())
# Reference: deterministic input -> latent and action, for the Rust test.
elu = lambda x: np.where(x > 0, x, np.expm1(x))
def mlp(ls, x):
    for i, (w, b) in enumerate(ls):
        x = w @ x + b
        if i < len(ls) - 1: x = elu(x)
    return x
h = np.sin(np.arange(2100, dtype=np.float64) * 0.37).astype(np.float32) * 0.2
lat = mlp(ad, h); act = mlp(body, np.concatenate([h, lat]))
json.dump({"latent": lat.tolist(), "action": act.tolist()}, open(dst + ".ref.json", "w"))
print("latent", lat, "action", act[:4])
