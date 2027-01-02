# train.py: fit a small MLP to hop's one-step state change, numpy only.
# state s = (x, z, vx, vz); the net predicts ds = s_next - s (normalized).
import json, os, sys, time
import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))

def load(path, max_traj=None):
    with open(os.path.join(HERE, path)) as f:
        d = np.loadtxt(f)
    if max_traj is not None:
        d = d[d[:, 0] < max_traj]
    X, Y = [], []
    for tid in np.unique(d[:, 0]):
        t = d[d[:, 0] == tid][:, 2:]
        X.append(t[:-1]); Y.append(t[1:] - t[:-1])
    return np.concatenate(X).astype(np.float32), np.concatenate(Y).astype(np.float32)

def silu(x): return x / (1 + np.exp(-np.clip(x, -60, 60)))
def dsilu(x):
    s = 1 / (1 + np.exp(-np.clip(x, -60, 60))); return s * (1 + x * (1 - s))

def train(X, Y, Xv, Yv, steps, H=128, lr=2e-3, bs=512, seed=0):
    rng = np.random.default_rng(seed)
    xm, xs = X.mean(0), X.std(0) + 1e-6
    ym, ys = Y.mean(0), Y.std(0) + 1e-6
    Xn, Yn = (X - xm) / xs, (Y - ym) / ys
    Xvn, Yvn = (Xv - xm) / xs, (Yv - ym) / ys
    sizes = [4, H, H, 4]
    W = [rng.normal(0, np.sqrt(2 / a), (a, b)).astype(np.float32) for a, b in zip(sizes, sizes[1:])]
    b = [np.zeros(n, np.float32) for n in sizes[1:]]
    params = W + b
    m = [np.zeros_like(p) for p in params]; v = [np.zeros_like(p) for p in params]
    def fwd(x):
        z1 = x @ W[0] + b[0]; a1 = silu(z1)
        z2 = a1 @ W[1] + b[1]; a2 = silu(z2)
        return z1, a1, z2, a2, a2 @ W[2] + b[2]
    curve = []
    t0 = time.time()
    for it in range(1, steps + 1):
        idx = rng.integers(0, len(Xn), bs)
        x, y = Xn[idx], Yn[idx]
        z1, a1, z2, a2, out = fwd(x)
        g = 2 * (out - y) / out.size
        gW2 = a2.T @ g; gb2 = g.sum(0)
        g2 = (g @ W[2].T) * dsilu(z2)
        gW1 = a1.T @ g2; gb1 = g2.sum(0)
        g1 = (g2 @ W[1].T) * dsilu(z1)
        gW0 = x.T @ g1; gb0 = g1.sum(0)
        grads = [gW0, gW1, gW2, gb0, gb1, gb2]
        cur_lr = lr * 0.5 * (1 + np.cos(np.pi * it / steps))
        for i, (p, gr) in enumerate(zip(params, grads)):
            m[i] = 0.9 * m[i] + 0.1 * gr
            v[i] = 0.999 * v[i] + 0.001 * gr * gr
            p -= cur_lr * (m[i] / (1 - 0.9 ** it)) / (np.sqrt(v[i] / (1 - 0.999 ** it)) + 1e-8)
        if it % 250 == 0 or it == 1:
            tr = float(np.mean((fwd(Xn[:20000])[-1] - Yn[:20000]) ** 2))
            va = float(np.mean((fwd(Xvn)[-1] - Yvn) ** 2))
            curve.append([it, tr, va])
            if it % 5000 == 0: print(f"  step {it} train {tr:.4f} val {va:.4f} ({time.time()-t0:.0f}s)", flush=True)
    r = lambda a: np.round(a.astype(np.float64), 5).tolist()
    return dict(W=[r(w) for w in W], b=[r(x) for x in b], xm=r(xm), xs=r(xs), ym=r(ym), ys=r(ys),
                curve=[[c[0], round(c[1], 5), round(c[2], 5)] for c in curve], n_samples=int(len(X)))

if __name__ == "__main__":
    steps = int(sys.argv[1]) if len(sys.argv) > 1 else 30000
    H = int(sys.argv[2]) if len(sys.argv) > 2 else 128
    few_n = int(sys.argv[3]) if len(sys.argv) > 3 else 15
    outfile = sys.argv[4] if len(sys.argv) > 4 else "weights.json"
    Xv, Yv = load("val.txt")
    out = {}
    for name, ntraj in [("few", few_n), ("many", None)]:
        X, Y = load("train_many.txt", ntraj)
        print(name, len(X), "samples", flush=True)
        out[name] = train(X, Y, Xv, Yv, steps, H=H)
        out[name]["n_traj"] = ntraj or 1500
    json.dump(out, open(outfile, "w"))
    print("wrote", outfile)
