"""Train the walking, jumping or get-up policy with PPO on this computer. Simulation only.

  python sim/train_walk.py --out ~/go1/runs/walk --minutes 60 [--task jump|rise|rough|two|diag] [--resume]

Writes last.pt every 50 iterations and one line per 10 iterations to log.csv. It stops itself when it
uses more memory than --max-gb.
"""
import argparse
import os
from pathlib import Path
import resource
import time

import numpy as np
import torch
from torch import nn

from fast_env import Go1


def mlp(i, sizes, o):
    layers = []
    for s in sizes:
        layers += [nn.Linear(i, s), nn.ELU()]
        i = s
    return nn.Sequential(*layers, nn.Linear(i, o))


class Norm(nn.Module):
    """Running mean and scale of the observations."""
    def __init__(self, n):
        super().__init__()
        self.register_buffer("mean", torch.zeros(n))
        self.register_buffer("var", torch.ones(n))
        self.register_buffer("count", torch.tensor(1e-4))

    def update(self, x):
        m, v, k = x.mean(0), x.var(0, unbiased=False), len(x)
        total = self.count + k
        d = m - self.mean
        self.var.copy_((self.var * self.count + v * k + d * d * self.count * k / total) / total)
        self.mean += d * k / total
        self.count.copy_(total.clamp(max=5e7))

    def forward(self, x):
        return ((x - self.mean) / (self.var.sqrt() + 1e-2)).clamp(-8, 8)


class Agent(nn.Module):
    """The actor sees what the robot measures. The critic also sees the simulator's true state."""
    def __init__(self, obs, priv, act):
        super().__init__()
        self.obs_norm, self.priv_norm = Norm(obs), Norm(priv)
        self.actor = mlp(obs, (256, 128, 64), act)
        self.critic = mlp(obs + priv, (256, 128, 64), 1)
        self.log_std = nn.Parameter(torch.full((act,), -0.2))
        with torch.no_grad():
            self.actor[-1].weight *= 0.01

    def value(self, o, p):
        return self.critic(torch.cat([o, p], -1)).squeeze(-1)


# Left and right of the robot swapped, as (index, sign). Joints: FR, FL, RR, RL x (hip, thigh, calf).
LEGS = [3, 4, 5, 0, 1, 2, 9, 10, 11, 6, 7, 8]
JOINTS = [-1., 1., 1.] * 4


def mirror(obs, priv):
    """Swaps for observations, privileged state (two-leg tasks only) and actions. The gait clock moves by half a turn."""
    fi, fs = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], [-1, 1, -1, 1, -1, 1, 1, -1, -1, 1, 1, 1]
    for k in range(3):
        fi, fs = fi + [12 + 12 * k + j for j in LEGS], fs + JOINTS
    fi, fs = fi + [48, 49], fs + [-1, -1]
    n = len(fi)
    oi, os_ = [h * n + j for h in range(obs // n) for j in fi], fs * (obs // n)
    pi = [0, 1, 2, 3, 5, 4, 7, 6, 8, 9, 10, 11, 12, 14, 13, 16, 15, 17, 18, 19]
    ps = [1, -1] + [1] * 18
    assert len(oi) == obs and len(pi) == priv
    make = lambda i, s: (lambda x, i=torch.tensor(i), s=torch.tensor(s, dtype=torch.float32): x[..., i] * s)
    return make(oi, os_), make(pi, ps), make(LEGS, JOINTS)


def main():
    a = argparse.ArgumentParser(description=__doc__)
    a.add_argument("--out", type=Path, required=True)
    a.add_argument("--task", choices=("walk", "jump", "rise", "rough", "two", "diag"), default="walk")
    a.add_argument("--minutes", type=float, default=60)
    a.add_argument("--robots", type=int, default=1024)
    a.add_argument("--threads", type=int, default=6)
    a.add_argument("--seed", type=int, default=1)
    a.add_argument("--max-gb", type=float, default=3)
    a.add_argument("--resume", action="store_true")
    a.add_argument("--start", type=Path, help="begin with the network of another run")
    a.add_argument("--top", type=float, default=2., help="highest speed in training, m/s")
    a.add_argument("--level", type=float, default=0., help="begin at this level")
    a = a.parse_args()
    os.nice(10)
    torch.set_num_threads(4)
    torch.manual_seed(a.seed)
    a.out.mkdir(parents=True, exist_ok=True)
    N, T, gamma, lam = a.robots, 24, .99, .95
    env = Go1(N, a.threads, a.seed, task=a.task)
    net = Agent(env.obs_n, env.priv_n, env.act_n)
    if a.task == "rise":
        nn.init.constant_(net.log_std, .2)  # large first motions, or it never rolls over
    two = a.task in ("two", "diag")
    if two:
        mo, mp, ma = mirror(env.obs_n, env.priv_n)
        nn.init.constant_(net.log_std, -.9)  # nobody balances with large random motions
    opt = torch.optim.Adam(net.parameters(), 1e-3)
    it, lr, level, best = 0, 1e-3, a.level, 0.
    if a.resume:
        s = torch.load(a.out / "last.pt", weights_only=True)
        net.load_state_dict(s["net"]); opt.load_state_dict(s["opt"])
        it, lr, level = s["it"], s["lr"], s["level"]
    elif a.start:
        net.load_state_dict(torch.load(a.start, weights_only=True)["net"])
        nn.init.constant_(net.log_std, -.9)
    # `level` 0..1 raises speed and disturbances while the robots follow the command well.
    def difficulty():
        # Two legs: first the help goes away, then come speed and disturbances.
        if two: env.set(.1 + .9 * max(0., level - 1), .1 + .9 * max(0., level - 1), help=max(0., 1 - level))
        else: env.set(.3 + .7 * level, .6 + (a.top - .6) * level)
    difficulty()
    O, P = env.reset()
    f = lambda *s: torch.zeros(T, N, *s)
    obs, priv, act, logp, val, rew, dead = f(env.obs_n), f(env.priv_n), f(env.act_n), f(), f(), f(), f()
    start, begin, steps = time.time(), it, 0
    mean, falls, ends = np.zeros(env.terms_n), 0, 0
    log = open(a.out / "log.csv", "a", buffering=1)
    if log.tell() == 0:
        log.write("it,minutes,steps_per_s,level,track,turn,gait,cost,power,vx_err,falls_per_min,std,lr\n")
    tick = time.time()
    while time.time() - start < a.minutes * 60:
        it += 1
        with torch.no_grad():
            for t in range(T):
                o, p = torch.from_numpy(O), torch.from_numpy(P)
                net.obs_norm.update(o); net.priv_norm.update(p)
                if two: net.obs_norm.update(mo(o)); net.priv_norm.update(mp(p))
                obs[t], priv[t] = net.obs_norm(o), net.priv_norm(p)
                mu, std = net.actor(obs[t]), net.log_std.exp()
                act[t] = mu + std * torch.randn_like(mu)
                logp[t] = (-.5 * ((act[t] - mu) / std) ** 2 - net.log_std).sum(-1)
                val[t] = net.value(obs[t], priv[t])
                O, P, r, d = env.step(act[t].numpy())
                rew[t] = torch.from_numpy(r)
                dead[t] = torch.from_numpy((d != 0).astype(np.float32))
                # A time limit is not a failure: add the value of the state that was cut off.
                cut = np.flatnonzero(d == 2)
                if len(cut):
                    rew[t, cut] += gamma * net.value(obs[t][cut], net.priv_norm(torch.from_numpy(env.last[cut])))
                mean += env.terms.mean(0); falls += int((d == 1).sum()); ends += 1
            nv = net.value(net.obs_norm(torch.from_numpy(O)), net.priv_norm(torch.from_numpy(P)))
            adv, g = f(), torch.zeros(N)
            for t in reversed(range(T)):
                delta = rew[t] + gamma * nv * (1 - dead[t]) - val[t]
                g = delta + gamma * lam * (1 - dead[t]) * g
                adv[t], nv = g, val[t]
            ret = (adv + val).flatten()
            flat = [x.flatten(0, 1) for x in (obs, priv, act, logp)] + [((adv - adv.mean()) / (adv.std() + 1e-8)).flatten(), ret, val.flatten()]
            if two:
                # Every experience also counts with left and right swapped, so both legs learn the same.
                raw = lambda n, x: x * (n.var.sqrt() + 1e-2) + n.mean
                flip = (net.obs_norm(mo(raw(net.obs_norm, flat[0]))), net.priv_norm(mp(raw(net.priv_norm, flat[1]))), ma(flat[2]))
                flat = [torch.cat([x, y]) for x, y in zip(flat, (*flip, *flat[3:]))]
            mu_old = net.actor(flat[0]); std_old = net.log_std.exp().clone()
        kls = []
        for _ in range(4):
            for b in torch.randperm(len(flat[0])).chunk(4):
                o, p, ac, lp, ad, rt, v0 = (x[b] for x in flat)
                mu, std = net.actor(o), net.log_std.exp()
                new = (-.5 * ((ac - mu) / std) ** 2 - net.log_std).sum(-1)
                ratio = (new - lp).exp()
                v = net.value(o, p)
                clipped = v0 + (v - v0).clamp(-.2, .2)
                loss = (-torch.min(ratio * ad, ratio.clamp(.8, 1.2) * ad).mean()
                        + torch.max((v - rt) ** 2, (clipped - rt) ** 2).mean() - dict(rise=.01, two=.001, diag=.001).get(a.task, .004) * net.log_std.sum())
                opt.zero_grad(); loss.backward()
                nn.utils.clip_grad_norm_(net.parameters(), 1.)
                with torch.no_grad():
                    kl = (torch.log(std / std_old) + (std_old ** 2 + (mu - mu_old[b]) ** 2) / (2 * std ** 2) - .5).sum(-1).mean().item()
                kls.append(kl)
                lr = max(1e-5, lr / 1.5) if kl > .02 else min(1e-3, lr * 1.5) if kl < .005 else lr
                for group in opt.param_groups: group["lr"] = lr
                opt.step()
        with torch.no_grad():
            net.log_std.clamp_(-2.5, .3)
        steps += N * T
        if not np.isfinite(loss.item()):
            raise SystemExit("training diverged")
        if it % 10 == 0:
            m = mean / ends
            fpm = falls / (ends * N * .02 / 60)
            if two:
                # Term 5 is the time ordered up but not up: without it, robots that never get up stay hidden behind those that begin upright.
                if m[0] > .65 and m[2] > .4 and fpm < 6 and (a.task != "two" or m[5] < .10): level = min(2., level + .01)
                elif fpm > 16 and level > 0: level = max(0., level - .01)
            # Robots that never leave the ground already get .88 for the feet of a jump: ask for more.
            need = dict(walk=(.75, .65, .8), jump=(.9, .5, .94), rise=(.7, .65, .5), rough=(.65, .55, .55)).get(a.task)
            if two: pass
            elif all(x > y for x, y in zip(m, need)) and fpm < 1.5: level = min(1., level + .02)
            elif fpm > 6 and level > 0: level = max(0., level - .02)
            difficulty()
            log.write(f"{it},{(time.time()-start)/60:.2f},{10*N*T/(time.time()-tick):.0f},{level:.2f}," + ",".join(f"{x:.3f}" for x in m)
                      + f",{fpm:.2f},{net.log_std.exp().mean().item():.3f},{lr:.1e}\n")
            mean, falls, ends, tick = np.zeros(env.terms_n), 0, 0, time.time()
            rss = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / (2**30 if os.uname().sysname == "Darwin" else 2**20)
            if rss > a.max_gb:
                raise SystemExit(f"memory limit: {rss:.1f} GB")
        if it % 50 == 0 or time.time() - start >= a.minutes * 60:
            tmp = a.out / "last.tmp"
            torch.save(dict(net=net.state_dict(), opt=opt.state_dict(), it=it, lr=lr, level=level), tmp)
            tmp.replace(a.out / "last.pt")
    print(f"{it - begin} iterations, {steps / 1e6:.1f} M ticks, level {level:.2f}, peak "
          f"{resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 2**30:.2f} GB")


if __name__ == "__main__":
    main()
