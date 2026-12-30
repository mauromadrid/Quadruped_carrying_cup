import numpy as np, torch, sys, env as E
from ppo_net import AC
e = E.Env(4, threads=1); c = torch.load(sys.argv[1], weights_only=False); f = AC(96, 12); f.load_state_dict(c['f']); e.mi[:] = 6 * e.p.nvar
q = np.zeros(e.nq); v = np.zeros(e.nv); qt = np.array([.99, .02, -.03, .05]); q[:3] = (2.3, .1, 1.45) if E.BACK else (1.1, .1, .75); q[3:7] = qt / np.linalg.norm(qt); q[e.qi] = E.QS + .05 * np.arange(1, 13); v[:3] = .3, .05, -.1; v[3:6] = .1, -.2, .3; v[e.vi] = .3 * np.arange(12, 0, -1)
e.st[:, 1:1 + e.nq] = q; e.st[:, 1 + e.nq:1 + e.nq + e.nv] = v; e.act[:] = 0; e.cmd[:] = [-.3 if E.BACK else .4, 0, 0]; e.dr[:] = 0; ref = f.pi(torch.from_numpy(e.obs(False)))[0].detach().numpy(); print('PAR a', f.pi(torch.from_numpy(e.obs(False)))[0].detach().numpy().round(4))

if len(sys.argv) > 2:       # reference step for tests/control/tRlLegs.m, added to the exported weights
    from scipy.io import loadmat, savemat
    M = {k: v for k, v in loadmat(sys.argv[2]).items() if k[0] != '_'}; M.update(ref_p=q[:3], ref_q=q[3:7], ref_v=v[:3], ref_w=v[3:6], ref_j=q[e.qi], ref_jd=v[e.vi], ref_a=ref); savemat(sys.argv[2], M)
