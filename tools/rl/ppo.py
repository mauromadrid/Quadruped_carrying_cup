"""PPO for the stair task. python ppo.py NAME HOURS [RESUME.pt] ; saves runs/NAME.pt and a log line every 10 updates."""
import sys, time, os, numpy as np, torch, torch.nn as nn
from env import Env
name, hours = sys.argv[1], float(sys.argv[2]); torch.set_num_threads(8); torch.manual_seed(0); os.makedirs('runs', exist_ok=True)
N, H, EP, MB, GAM, LAM, CLIP = 2048, 24, 5, 4, .99, .95, .2
from ppo_net import AC
e = Env(N); f = AC(e.nobs, e.nact); lr = 1e-4 if len(__import__('sys').argv) > 3 else 1e-3; opt = torch.optim.Adam(f.parameters(), lr); it0 = 0
if len(sys.argv) > 3: c = torch.load(sys.argv[3], weights_only=False); f.load_state_dict(c['f']); it0 = c['it']; e.lev[:] = c['lev'] if os.environ.get('LEV') != '0' else np.random.default_rng(0).integers(0, 2, N); e.reset(np.arange(N))
o = torch.from_numpy(e.obs()); t0 = time.time(); it = it0; ok = []; fl = []
while time.time() - t0 < hours * 3600:
    B = {k: [] for k in 'o a l r d v'.split()}; parts = {}
    with torch.no_grad():
        for _ in range(H):
            p = f.dist(o); a = p.sample(); v = f.v(o)[:, 0]; o1, r, term, done, info = e.step(a.numpy().astype(float)); o1 = torch.from_numpy(o1); r = torch.from_numpy(r)
            r = r + GAM * v * torch.from_numpy(done & ~term)                      # time limit is no failure: value carried on
            for k, x in zip(B, (o, a, p.log_prob(a).sum(1), r, torch.from_numpy(done).float(), v)): B[k].append(x)
            ok += list(info['ok']); fl += list(info['fall']); o = o1
            for k, x in info['parts'].items(): parts[k] = parts.get(k, 0) + x / H
        B = {k: torch.stack(x) for k, x in B.items()}; nv = f.v(o)[:, 0]; adv = torch.zeros(H, N); g = 0
        for k in reversed(range(H)):
            m = 1 - B['d'][k]; g = B['r'][k] + GAM * nv * m - B['v'][k] + GAM * LAM * m * g; adv[k] = g; nv = B['v'][k]
        ret = adv + B['v']; F = [x.reshape(H * N, *x.shape[2:]) for x in (B['o'], B['a'], B['l'], (adv - adv.mean()) / (adv.std() + 1e-8), ret)]; mu0 = f.dist(F[0]).loc; sd0 = f.ls.clamp(-2.5, .5).exp().clone()
    for _ in range(EP):
        for i in torch.randperm(H * N).chunk(MB):
            O, A, L, D, R = (x[i] for x in F); p = f.dist(O); rt = (p.log_prob(A).sum(1) - L).exp()
            loss = -torch.min(rt * D, rt.clamp(1 - CLIP, 1 + CLIP) * D).mean() + 1.0 * (f.v(O)[:, 0] - R).pow(2).mean() - float(__import__('os').environ.get('ENT', .005)) * p.entropy().sum(1).mean()
            opt.zero_grad(); loss.backward(); nn.utils.clip_grad_norm_(f.parameters(), 1.0); opt.step()
        with torch.no_grad():
            sd = f.ls.clamp(-2.5, .5).exp(); kl = (torch.log(sd / sd0) + (sd0 ** 2 + (f.pi(F[0]) - mu0) ** 2) / (2 * sd ** 2) - .5).sum(1).mean().item()
        lr = min(max(lr / 1.5 if kl > .02 else lr * 1.5 if kl < .005 else lr, 1e-5), 1e-3); opt.param_groups[0]['lr'] = lr
    it += 1
    if it % 10 == 0:
        ok, fl = ok[-4000:], fl[-4000:]; torch.save({'f': f.state_dict(), 'it': it, 'lev': e.lev}, f'runs/{name}.pt')
        print(f'{(time.time() - t0) / 60:.1f} min it {it} {it * H * N / 1e6:.1f}M rew {B["r"].mean():.4f} level {e.lev.mean():.2f} top {np.mean(e.lev >= 6):.2f} ok {np.mean(ok or [0]):.2f} fall {np.mean(fl or [0]):.2f} sd {f.ls.exp().mean():.2f} lr {lr:.0e} | ' + ' '.join(f'{k} {x:.2f}' for k, x in parts.items()), flush=True)
