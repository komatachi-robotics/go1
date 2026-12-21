"""Simulation only. Benchmark PPO on Go1 with synthetic depth and Rust terrain observations."""
import argparse
import os
from pathlib import Path
import subprocess
import time

import gymnasium as gym
import mujoco as mj
import numpy as np


def scene(kind, scale=1.):
    path = Path(os.environ["MENAGERIE"]).resolve()
    xml = (path / "go1.xml").read_text().replace('meshdir="assets"', f'meshdir="{path}/assets"')
    # Two platforms with a recessed floor. Group 5 isolates terrain for ray casting.
    def box(start, end, top, name=""):
        return (f'<geom name="{name}" type="box" group="5" pos="{(start+end)/2} 0 {top-.25}" '
                f'size="{(end-start)/2} 2 .25"/>')

    terrain = box(-2, .65, 0)
    terrain += box(.65, 6, .10*scale if kind == "step" else 0)
    if kind == "gap":
        terrain = box(-2, .65, 0) + box(.65, .65+.30*scale, -.25, "forbidden") + box(.65+.30*scale, 6, 0)
    if kind == "hurdle":
        terrain += box(.65, .75, .12*scale, "forbidden")
    xml = xml.replace("</mujoco>", '<sensor><accelerometer site="imu"/></sensor></mujoco>')
    model = mj.MjModel.from_xml_string(xml.replace("<worldbody>", "<worldbody>" + terrain))
    # Explicit damping keeps the accelerometer consistent with the velocity update.
    model.opt.disableflags |= mj.mjtDisableBit.mjDSBL_EULERDAMP
    return model


def displacement(previous, current, stance):
    """Foot positions relative to trunk, rotated into gravity-aligned world axes."""
    if not stance.any():
        return np.zeros(3)
    return (previous[stance] - current[stance]).mean(axis=0)


class Terrain(gym.Env):
    def __init__(self):
        self.models = {k: scene(k) for k in ("flat", "step", "gap", "hurdle")}
        self.levels = [{k: scene(k, scale) for k in self.models} for scale in (.25, .5, .75)] + [self.models]
        self.training_steps = 0
        self.budget = 0
        self.action_space = gym.spaces.Box(-1., 1., (12,), np.float32)
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, (200,), np.float32)
        v, u = np.indices((32, 48))
        rays = np.stack([np.ones_like(u), (23.5-u)/24, (15.5-v)/24], -1).reshape(-1, 3)
        self.norm = np.linalg.norm(rays, axis=1)
        self.rays = rays / self.norm[:, None]
        self.ids = np.empty(len(rays), np.int32)
        self.dist = np.empty(len(rays))
        target = Path(os.environ.get("CARGO_TARGET_DIR", "target"))
        self.pipe = subprocess.Popen([target / "release/examples/depth_pipe"],
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE)

    def close(self):
        self.pipe.stdin.close()
        self.pipe.stdout.close()
        self.pipe.wait()

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        kind = options["kind"] if options else self.np_random.choice(list(self.models))
        # Increase obstacle height and gap width on episode boundaries.
        level = min(3, 4*self.training_steps // self.budget) if self.budget else 3
        self.m = (self.models if options else self.levels[level])[kind]
        self.training = options is None
        self.noise = np.random.default_rng(42 if options else self.np_random.integers(2**32))
        self.imu_noise = self.noise.normal(0, .03, (400, 10, 3))
        self.d = mj.MjData(self.m)
        mj.mj_resetDataKeyframe(self.m, self.d, 0)
        if options:
            self.d.qpos[0] = options.get("start", 0.)
        mj.mj_forward(self.m, self.d)
        self.feet = [self.m.geom(k).id for k in ("FR", "FL", "RR", "RL")]
        self.pos = np.array([0., 0., .27])
        self.velocity = np.zeros(3)
        self.foot_pos = self.pos.copy()
        self.prev = self.d.geom_xpos[self.feet] - self.d.qpos[:3]
        self.contact = np.zeros(4, bool)
        self.steps = 0
        return self.observe(), {}

    def observe(self):
        d = self.d
        # Simulated encoders + attitude give relative foot vectors. No absolute
        # translation enters the map. Track foot-only odometry separately for comparison.
        relative = d.geom_xpos[self.feet] - d.qpos[:3]
        contact = np.isin(self.feet, d.contact.geom)
        self.foot_pos += displacement(self.prev, relative, self.contact & contact)
        self.prev, self.contact = relative, contact
        rot = d.body("trunk").xmat.reshape(3, 3)
        yaw = np.arctan2(rot[1, 0], rot[0, 0])
        mount = rot @ [.2, 0., .04]
        c, s = np.cos(.45), np.sin(.45)
        camera = rot @ [[c, 0, s], [0, 1, 0], [-s, 0, c]]
        mj.mj_multiRay(self.m, d, d.qpos[:3]+mount, (self.rays @ camera.T).ravel(),
                       np.array([0, 0, 0, 0, 0, 1], np.uint8), True, -1,
                       self.ids, self.dist, None, len(self.dist), 3.)
        frame = np.r_[self.steps == 0, self.pos, yaw, self.pos+mount,
                      camera.ravel(), self.dist/self.norm].astype("<f4")
        self.pipe.stdin.write(frame.tobytes())
        self.pipe.stdin.flush()
        terrain = np.frombuffer(self.pipe.stdout.read(168*4), "<f4", count=168)
        phase = self.steps * 2*np.pi / 20
        return np.r_[rot[2], d.qvel[3:6], d.qpos[7:], d.qvel[6:]*.1, np.sin(phase), np.cos(phase), terrain].astype(np.float32)

    def step(self, action):
        d = self.d
        # Diagonal pairs alternate stance. PPO learns joint residuals.
        phase = self.steps * 2*np.pi / 20
        diagonal = np.array([1., -1., -1., 1.])
        lift = np.maximum(0., diagonal*np.sin(phase))
        reference = self.m.key_ctrl[0].copy()
        rot = d.body("trunk").xmat.reshape(3, 3)
        yaw = np.arctan2(rot[1, 0], rot[0, 0])
        turn = np.clip(.25*yaw + .03*d.qvel[5], -.08, .08)
        stride = .16 + turn*np.array([-1., 1., -1., 1.])
        reference[1::3] += stride*diagonal*np.cos(phase) + .26*lift
        reference[2::3] -= .52*lift
        d.ctrl[:] = reference + .15 * np.clip(action, -1, 1)
        # The simulated IMU is at the trunk origin. Integrate specific force
        # at the physics rate, using the orientation at the same instant.
        dt = self.m.opt.timestep
        for noise in self.imu_noise[self.steps]:
            mj.mj_step(self.m, d)
            acc = d.site("imu").xmat.reshape(3, 3) @ (d.sensordata + noise) + self.m.opt.gravity
            self.velocity += dt * acc
            self.pos += dt * self.velocity
        mj.mj_forward(self.m, d)
        self.steps += 1
        self.training_steps += int(self.training)
        obs = self.observe()
        fell = bool(obs[2] < .65 or d.qpos[2] < .15)
        heading = d.body("trunk").xmat[0]
        reward = (2 * np.clip(d.qvel[0], -.5, .55) - abs(d.qvel[1])
                  - (1-heading) - .5*abs(d.qpos[1]) - .04*np.mean(action**2))
        return obs, float(reward - 5*fell), fell, self.steps >= 400, {}


def check(env):
    feet = np.zeros((4, 3))
    moved = feet - [.05, -.02, 0]
    moved[0] = 10
    np.testing.assert_allclose(displacement(feet, moved, np.array([False, True, True, True])),
                               [.05, -.02, 0])
    assert not displacement(feet, moved, np.zeros(4, bool)).any()
    for kind in ("step", "gap", "hurdle", "flat"):
        obs, _ = env.reset(options={"kind": kind})
        assert env.observation_space.contains(obs) and np.isfinite(obs).all()
        heights, known = obs[32:].reshape(2, 12, 7)
        valid = known.astype(bool)
        z = heights + .27
        print(kind, valid.sum(), "known, z range", z[valid].min(), z[valid].max())
        assert valid.sum() > 25
        if kind == "flat":
            assert np.max(abs(z[valid])) < .001
        elif kind == "gap":
            assert not valid[5].any() or np.all(z[5][valid[5]] < -.05)
        else:
            assert abs(z[valid].max() - (.1 if kind == "step" else .12)) < .001
    for _ in range(100):
        _, _, fell, _, _ = env.step(np.zeros(12))
        assert not fell
    error = np.linalg.norm(env.pos-env.d.qpos[:3])
    print("trot odometry error (m)", error)
    print("reference xyz", env.d.qpos[:3], "imu", env.pos, "foot", env.foot_pos)
    assert error < .05 and env.d.qpos[0] > .3


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--steps", type=int, default=0)
    parser.add_argument("--save")
    args = parser.parse_args()
    env = Terrain()
    try:
        check(env)
        if args.steps:
            import torch
            from stable_baselines3 import PPO
            torch.set_num_threads(1)
            model = PPO("MlpPolicy", env, device="cpu", seed=7, n_steps=512,
                        batch_size=128, n_epochs=5, policy_kwargs={"net_arch": [128, 128]})
            start = time.perf_counter()
            env.budget = args.steps
            model.learn(args.steps)
            elapsed = time.perf_counter()-start
            print(f"{model.num_timesteps} steps in {elapsed:.2f}s, {model.num_timesteps/elapsed:.1f} steps/s")
            if args.save:
                model.save(args.save)
            for label in ("reference", "ppo", "masked"):
                for kind in env.models:
                    obs, _ = env.reset(options={"kind": kind})
                    for i in range(400):
                        if label == "masked":
                            obs[32:] = 0
                        action = (np.zeros(12) if label == "reference" else
                                  model.predict(obs, deterministic=True)[0])
                        obs, _, fell, done, _ = env.step(action)
                        if fell or done:
                            break
                    print(label, kind, i+1, "steps, fell", fell, "xyz", env.d.qpos[:3],
                          "IMU error (m)", np.linalg.norm(env.pos-env.d.qpos[:3]),
                          "foot error (m)", np.linalg.norm(env.foot_pos-env.d.qpos[:3]))
    finally:
        env.close()
