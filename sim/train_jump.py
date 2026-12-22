"""Simulation-only cross-entropy search for a standing Go1 jump."""
import argparse

import mujoco as mj
import numpy as np

from train_terrain import Terrain, scene


def pose(bend, swing, pitch, split):
    """Symmetric left/right leg targets with separate front and rear offsets."""
    pair = np.array([1., 1., -1., -1.])
    knee = bend + pitch*pair
    return np.stack([np.zeros(4), knee+swing+split*pair, -2*knee], 1).ravel()


def rollout(model, params, start=.27, audit=False, clearance_feet=None):
    data = mj.MjData(model)
    mj.mj_resetDataKeyframe(model, data, 0)
    data.qpos[0] = start
    targets = [pose(*params[i:i+4]) for i in (0, 4, 8)] + [model.key_ctrl[0]]
    stops = np.cumsum([14, round(params[12]), round(params[13]), 150])
    forbidden = mj.mj_name2id(model, mj.mjtObj.mjOBJ_GEOM, "forbidden")
    struck = False
    peak = flight = longest = 0
    low = .3
    for i in range(150 if clearance_feet is None else 90):
        data.ctrl[:] = targets[np.searchsorted(stops, i, side="right")]
        if audit:
            # Check every physics tick for contact with the middle box.
            for _ in range(10):
                mj.mj_step(model, data)
                if data.ncon and forbidden in data.contact.geom:
                    struck = True
        else:
            mj.mj_step(model, data, nstep=10)
        peak = max(peak, data.qpos[2])
        flight = flight+1 if data.ncon == 0 else 0
        longest = max(longest, flight)
        if clearance_feet is not None:
            p = data.geom_xpos[clearance_feet]
            low = min(low, np.min(p[:, 2] + 1.5*np.maximum(0, abs(p[:, 0]-.7)-.085)))
        if data.xmat[1, 8] < .6 or (clearance_feet is None and data.qpos[2] < .115):
            break
    if clearance_feet is not None:
        score = low*4 + .9*min(1.05, p[:, 0].min()) + .003*i + .2*data.xmat[1, 8]
        return score, low, i == 89
    mj.mj_forward(model, data)
    feet = [model.geom(name).id for name in ("FR", "FL", "RR", "RL")]
    rear = data.geom_xpos[feet, 0].min()
    speed = np.linalg.norm(data.qvel[:6])
    upright = data.xmat[1, 8]
    stable = (i == 149 and upright > .98 and speed < .1
              and np.isin(feet, data.contact.geom).all())
    score = (min(rear, 1.05) + .35*min(peak, .55) + .005*i + .2*upright
             + .25*stable - .05*min(speed, 4))
    return score, float(rear), float(peak), longest, bool(stable), struck


def train(models, seed, generations):
    rng = np.random.default_rng(seed)
    mean = np.array([1.13, -.1, 0., 0., .45, .42, 0., 0., 1.12, -.2, 0., 0., 6., 8.])
    std = np.array([.08, .24, .1, .14, .12, .32, .13, .2, .1, .25, .1, .2, 2, 4])
    for kind in ("flat", "step", "gap"):
        best = -np.inf
        for _ in range(generations):
            choices = rng.normal(mean, std, size=(48, 14))
            choices[:, 12:] = np.clip(choices[:, 12:], 3, 18)
            scores = np.array([rollout(models[kind], x)[0] for x in choices])
            elite = choices[scores.argsort()[-8:]]
            if scores.max() > best:
                best = scores.max()
                winner = choices[scores.argmax()]
            mean = elite.mean(axis=0)
            std = .65*std + .35*elite.std(axis=0)
        print(kind, winner.tolist(), flush=True)
        yield winner


# Gap-stage winner, seed 42, eight generations per course. Simulation only.
JUMP = [
    1.1474891271521055, -0.3051495504360638, 0.13068460189425468, -0.02470899495926785,
    0.3926332814280535, 0.8677726473176303, -0.02982891365771517, -0.003304704550589283,
    0.9558710896487453, -0.822783087925047, 0.06940009257487408, 0.1344944314545458,
    6.932519734431017, 5.554417273543368,
]


HURDLE = [
    1.2293911486219322, -0.44592925711603026, 0.12383910226190795, 0.005501734939901392,
    0.42881523878417555, 0.839449577655983, -0.125435809541713, 0.08755964734513674,
    0.8261296888852365, -1.0334809649630607, -0.13629734748157454, -0.04131455325364889,
    9.056165467717346, 14.443592161554541,
]


def select_jump(obs):
    # Fixed standing pose, body height 27 cm. Require observed ground
    # beyond the feature. Unknown cells alone cannot trigger the jump.
    heights, known = obs[32:].reshape(2, 12, 7)
    high = ((abs(heights[:4] + .27) > .065) & (known[:4] > 0)).sum(axis=1)
    landing = ((heights[4:7] >= -.30) & (known[4:7] > 0)).sum(axis=1)
    if high.max() < 5 or landing.max() < 5:
        return None
    raised = ((heights[:4] > -.205) & (known[:4] > 0)).sum(axis=1)
    level = ((abs(heights[4:7] + .27) < .035) & (known[4:7] > 0)).sum(axis=1)
    return HURDLE if raised.max() >= 5 and level.max() >= 5 else JUMP


def verify():
    env = Terrain()
    try:
        assert select_jump(np.zeros(200)) is None
        for kind, model in env.models.items():
            for start in (.25, .26, .27, .28, .29):
                obs, _ = env.reset(options={"kind": kind, "start": start})
                params = select_jump(obs)
                if kind == "flat":
                    assert params is None
                    continue
                assert params is not None, (kind, start)
                _, rear, peak, air, stable, hit = rollout(model, params, start, audit=True)
                edge = {"step": .65, "gap": .95, "hurdle": .75}[kind]
                clear = stable and rear > edge+.023 and air >= 5
                if kind != "step":
                    clear = clear and not hit
                print(kind, start, "arc", "high clearance" if params is HURDLE else "standard", "stable", stable, "rear", round(rear, 3),
                      "peak", round(peak, 3), "air ticks", air, "clear", clear)
                assert clear, (kind, start)
    finally:
        env.close()


def refine_hurdle(models, initial, seed=42):
    """Reward foot clearance over the hurdle span before testing actual contact."""
    flat, hurdle = models["flat"], models["hurdle"]
    feet = [flat.geom(name).id for name in ("FR", "FL", "RR", "RL")]
    rng = np.random.default_rng(seed)
    mean = initial
    std = np.array([.04, .1, .04, .06, .06, .13, .06, .1, .13, .27, .15, .25, 1.3, 4])
    for _ in range(30):
        choices = rng.normal(mean, std, size=(60, 14))
        choices[:, 12:] = np.clip(choices[:, 12:], 3, 24)
        scores = []
        for x in choices:
            score, low, finished = rollout(flat, x, clearance_feet=feet)
            if low > .10 and finished:
                result = rollout(hurdle, x, audit=True)
                score += .3*result[4] + .3*(not result[5])
                if result[4] and not result[5] and result[1] > .8:
                    if all(rollout(hurdle, x, s, True)[4:] == (True, False)
                           for s in (.25, .26, .28, .29)):
                        return x
            scores.append(score)
        elite = choices[np.argsort(scores)[-9:]]
        mean = elite.mean(axis=0)
        std = .75*std + .25*elite.std(axis=0)
    raise RuntimeError("No clean hurdle landing found")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--generations", type=int, default=0)
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()
    if args.generations < 0:
        parser.error("generations must be nonnegative")
    if args.generations:
        models = {k: scene(k) for k in ("flat", "step", "gap", "hurdle")}
        for x in train(models, args.seed, args.generations):
            for kind, m in models.items():
                print(kind, rollout(m, x), flush=True)
        print("hurdle", refine_hurdle(models, x, args.seed).tolist())
    verify()
