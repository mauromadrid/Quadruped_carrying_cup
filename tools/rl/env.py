"""Vectorised stair task for the B2 + Z1. N robots, each with its own MjModel out of a pool (step height, friction, mass, motors)."""
import os, numpy as np, mujoco
from mujoco import rollout
from build import build, idx, JN, LEGS, TMAX
FEET = ['FR_foot', 'FL_foot', 'RR_foot', 'RL_foot']
QS = np.array([0, .8, -1.5] * 4); QA = np.array([0., .6, -1.2, .6, 0, 0]); QC = np.array([0.09, 1.88, -1.52, 0.18, -0.08, 0.04]); STEADY = float(os.environ.get('STEADY', 1))     # standing legs, folded arm
RISERS = np.array([0, .02, .05, .08, .11, .14, .17, .19]); TREAD = .28; NB = 30; X0 = 1.0; TOP = 1.5; NSUB = 5; DT = .004
KICK = float(os.environ.get('KICK', 1)); WALL, SLIP = float(os.environ.get('WALL', 0)), float(os.environ.get('SLIP', .1)); SHIN = float(os.environ.get('SHIN', 1)); VLO, VHI = float(os.environ.get('VLO', .1)), float(os.environ.get('VHI', .4)); BACK = os.environ.get('BACK') == '1'            # learn the way down: the same stairs, walking backward from the top landing
GX = np.linspace(-.9, .6, 16) if BACK else np.linspace(-.6, .9, 16); GY = np.array([-.25, 0, .25])                     # height samples in the body's heading frame

class Pool:
    def __init__(s, nvar=6, seed=0):
        r = np.random.default_rng(seed); s.models = []; s.level = []; s.tread = []; s.nst = []
        for L, h in enumerate(RISERS):
            for v in range(nvar):
                td = TREAD if v == 0 else r.uniform(.26, .34); mu = .6 if v == 0 else r.uniform(.45, 1.0)
                # variants 0, 1, ..: 6 steps up, platform, 6 down as in Simscape; the last half: 30 steps, never at the top in one episode
                ns = 6 if v < nvar // 2 else NB; s.nst.append(ns)
                st = [(X0 + td * i, X0 + td * (2 * ns - 1 - i) + TOP, max(h * (i + 1), 1e-3) if h > 0 else 1e-4) if i < ns else (-40 - i, -39.5 - i, 1e-4) for i in range(NB)]
                sp = build(steps=st, mu=mu, dt=DT, lock=[QA, QC, QC + r.uniform(-.25, .25, 6)][v % 3])
                for i, a in enumerate(sp.actuators):
                    leg = i < 12; k = 1 if v == 0 else r.uniform(.85, 1.15); kp, kd = ((250 * k, 6 * k) if leg else (150, 8))
                    a.gainprm[0] = kp; a.biastype = mujoco.mjtBias.mjBIAS_AFFINE; a.biasprm[1] = -kp; a.biasprm[2] = -kd; a.forcelimited = True; a.forcerange = [-TMAX[i], TMAX[i]]
                if v % 3: b = sp.body('gripperStator') if sp.body('gripperStator') else sp.body('link06'); b.add_geom(type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[.03, 0, 0], pos=[.1, 0, 0], mass=.5, contype=0, conaffinity=0)   # the cup
                if v: sp.body('base_link').mass *= r.uniform(.85, 1.15)
                S, O = mujoco.mjtSensor, mujoco.mjtObj
                for f in FEET: sp.add_sensor(type=S.mjSENS_FRAMEPOS, objtype=O.mjOBJ_GEOM, objname=f)
                for f in FEET: sp.add_sensor(type=S.mjSENS_FRAMELINVEL, objtype=O.mjOBJ_BODY, objname=f)
                for f in FEET: sp.body(f).add_site(name=f, size=[.04, .04, .04]); sp.add_sensor(type=S.mjSENS_TOUCH, objtype=O.mjOBJ_SITE, objname=f)
                for n in LEGS: sp.add_sensor(type=S.mjSENS_JOINTACTFRC, objtype=O.mjOBJ_JOINT, objname=n)
                for f in FEET: c = f.replace('foot', 'calf'); sp.body(c).add_site(name=c, size=[.5, .5, .5]); sp.add_sensor(type=S.mjSENS_TOUCH, objtype=O.mjOBJ_SITE, objname=c)     # shins against the steps
                s.models.append(sp.compile()); s.level.append(L); s.tread.append(td)
        s.level = np.array(s.level); s.tread = np.array(s.tread); s.nst = np.array(s.nst); s.nvar = nvar

def qrot_inv(q, v):
    w, u = q[:, :1], q[:, 1:]; t = 2 * np.cross(v, u); return v + w * t + np.cross(t, u)

class Env:
    nobs = 3 + 3 + 3 + 3 + 12 + 12 + 12 + len(GX) * len(GY); nact = 12
    def __init__(s, n=1024, threads=16, seed=0, steady=STEADY):
        s.n = n; s.r = np.random.default_rng(seed); s.p = Pool(seed=seed); m = s.p.models[0]; s.nq, s.nv = m.nq, m.nv; s.qi, s.vi = idx(m, LEGS); s.steady = steady
        s.data = [mujoco.MjData(m) for _ in range(threads)]; s.ro = rollout.Rollout(nthread=threads)
        s.spec = mujoco.mjtState.mjSTATE_FULLPHYSICS; s.ns = mujoco.mj_stateSize(m, s.spec); s.lev = s.r.integers(0, 2, n); s.mi = np.zeros(n, int)
        s.st = np.zeros((n, s.ns)); s.act = np.zeros((n, 12)); s.act1 = np.zeros((n, 12)); s.cmd = np.zeros((n, 3)); s.t = np.zeros(n, int); s.x0 = np.zeros(n); s.air = np.zeros((n, 4)); s.top = np.zeros((n, 4)); s.lag = np.zeros(n, int); s.v1 = np.zeros((n, 6)); s.T = 1000; s.kick = .004; s.dr = np.zeros((n, 2))
        s.reset(np.arange(n)); s.t[:] = s.r.integers(0, s.T, n)
    def h(s, x, i=None):
        i = slice(None) if i is None else i; td = s.p.tread[s.mi[i]]; rh = RISERS[s.p.level[s.mi[i]]]; NST = s.p.nst[s.mi[i]]
        while td.ndim < x.ndim: td = td[..., None]; rh = rh[..., None]; NST = NST[..., None]
        up = np.clip(np.floor((x - X0) / td) + 1, 0, NST); xe = X0 + td * NST * 2 - td + TOP; dn = np.clip(np.floor((xe - x) / td) + 1, 0, NST)
        return rh * np.minimum(up, dn)
    def reset(s, i):
        k = len(i)
        if not k: return
        s.mi[i] = s.lev[i] * s.p.nvar + s.r.integers(0, s.p.nvar, k); q = np.zeros((k, s.nq)); v = np.zeros((k, s.nv)); yaw = s.r.uniform(-.15, .15, k)
        x = np.where(s.r.random(k) < .75, s.r.uniform(-.8, .3, k), X0 + s.p.tread[s.mi[i]] * s.p.nst[s.mi[i]] + .5); 
        if BACK: x = np.where(s.r.random(k) < .85, X0 + s.p.tread[s.mi[i]] * (s.p.nst[s.mi[i]] - 1) + s.r.uniform(.5, 1.1, k), s.r.uniform(-.5, .3, k))
        q[:, 0] = x; q[:, 1] = s.r.uniform(-.3, .3, k); q[:, 2] = s.h(x, i) + .56
        q[:, 3] = np.cos(yaw / 2); q[:, 6] = np.sin(yaw / 2); q[:, s.qi[:12]] = QS + s.r.uniform(-.1, .1, (k, 12)); v[:, :6] = s.r.uniform(-.2, .2, (k, 6))
        s.st[i] = 0; s.st[i, 1:1 + s.nq] = q; s.st[i, 1 + s.nq:1 + s.nq + s.nv] = v
        s.act[i] = 0; s.act1[i] = 0; s.t[i] = 0; s.x0[i] = x; s.air[i] = 0; s.v1[i] = v[:, :6]; s.top[i] = s.h(x[:, None] + np.array([.33, .33, -.33, -.33]), i)
        s.cmd[i, 0] = np.where(s.r.random(k) < .1, 0, s.r.uniform(.1, .5, k)); s.lag[i] = s.r.integers(0, 3, k); s.cmd[i, 1:] = 0
        if BACK: s.cmd[i, 0] = -np.where(s.cmd[i, 0] == 0, 0, s.r.uniform(VLO, VHI, k))
        s.dr[i] = s.r.uniform(-1, 1, (k, 2)) * [.05, .10]          # error of the estimated x and z (m), grows over 6 s and stays, as the EKF's in Simscape
    def split(s): return s.st[:, 1:1 + s.nq], s.st[:, 1 + s.nq:1 + s.nq + s.nv]
    def obs(s, noise=True):
        q, v = s.split(); qt = q[:, 3:7]; g = qrot_inv(qt, np.tile([0, 0, -1.], (s.n, 1))); vb = qrot_inv(qt, v[:, :3])
        yaw = np.arctan2(2 * (qt[:, 0] * qt[:, 3] + qt[:, 1] * qt[:, 2]), 1 - 2 * (qt[:, 2] ** 2 + qt[:, 3] ** 2)); s.yaw = yaw
        s.cmd[:, 2] = np.clip(-1.0 * yaw - .5 * q[:, 1] * (-1 if BACK else 1), -.5, .5)                  # hold the lane, as the path follower would
        ex, ez = s.dr.T * np.minimum(s.t * NSUB * DT / 6, 1)
        gx = ((q[:, 0] + ex)[:, None, None] + np.cos(yaw)[:, None, None] * GX[:, None] - np.sin(yaw)[:, None, None] * GY); hm = (s.h(gx) - (q[:, 2] + ez)[:, None, None] + .56).reshape(s.n, -1)
        o = np.concatenate([g, .25 * v[:, 3:6], vb, s.cmd * [2, 2, 1], q[:, s.qi[:12]] - QS, .05 * v[:, s.vi[:12]], s.act, 3 * np.clip(hm, -1, 1)], 1)
        if noise: o = o + s.r.uniform(-1, 1, o.shape) * np.concatenate([[.03] * 3, [.04] * 3, [.05] * 3, [0] * 3, [.01] * 12, [.05] * 12, [0] * 12, [.05] * hm.shape[1]])
        return o.astype(np.float32)
    def step(s, a):
        s.act1 = s.act; s.act = np.clip(a, -4, 4); u = QS + .25 * s.act; u0 = QS + .25 * s.act1; U = np.where((np.arange(NSUB) < s.lag[:, None])[:, :, None], u0[:, None], u[:, None])     # late commands: 0 to 8 ms
        k = np.where(s.r.random(s.n) < s.kick)[0]; s.st[np.ix_(k, 1 + s.nq + np.arange(6))] += s.r.normal(size=(len(k), 6)) * [.3, .3 * KICK, .1, .3 * KICK, .3, .2]      # a push about every 5 s
        x, y = s.ro.rollout([s.p.models[k] for k in s.mi], s.data, s.st, U); s.st = x[:, -1].copy(); y = y[:, -1]
        q, v = s.split(); qt = q[:, 3:7]; dt = NSUB * DT; fp = y[:, :12].reshape(-1, 4, 3); fv = y[:, 12:24].reshape(-1, 4, 3); ff = y[:, 24:28]; tau = y[:, 28:40]; shin = y[:, 40:44] > 1
        g = qrot_inv(qt, np.tile([0, 0, -1.], (s.n, 1))); vb = qrot_inv(qt, v[:, :3]); acc = (v[:, :6] - s.v1) / dt; s.v1 = v[:, :6].copy(); con = ff > 5
        yaw = 2 * np.arctan2(qt[:, 3], qt[:, 0]); vf = np.cos(yaw) * v[:, 0] + np.sin(yaw) * v[:, 1]; vl = -np.sin(yaw) * v[:, 0] + np.cos(yaw) * v[:, 1]; first = con & (s.air > 0); s.air += dt; mv = abs(s.cmd[:, 0]) > .05
        hb = q[:, 2] - s.h(q[:, 0, None] + np.array([-.33, 0, .33])).mean(1); clr = fp[:, :, 2] - s.h(fp[:, :, 0]) - .032
        gh = s.h(fp[:, :, 0]); new = con & (abs(clr) < .03) & ((gh < s.top - .01) if BACK else (gh > s.top + .01)); s.top = np.where(new, gh, s.top)     # a foot on a step higher than it ever stood
        td = s.p.tread[s.mi]; on = (q[:, 0] > X0 - .3) & (q[:, 0] < X0 + td * (s.p.nst[s.mi] - 1)); vz = v[:, 0] * on * RISERS[s.p.level[s.mi]] / td     # rise the slope needs at this speed
        wall = con & (abs(s.h(fp[:, :, 0] + .036) - s.h(fp[:, :, 0])) > .01) & ((fp[:, :, 2] - .032) < s.h(fp[:, :, 0] + .036) - .01)     # a foot pressed against the front of a step
        s.shin = shin; s.wall = wall
        R = {'wall': -WALL * wall.sum(1), 'shin': -SHIN * shin.sum(1), 'step': 2.0 * new.sum(1), 'speed': 1.5 * np.exp(-((vf - s.cmd[:, 0]) ** 2 + vl ** 2) / .05), 'turn': .5 * np.exp(-(v[:, 5] - s.cmd[:, 2]) ** 2 / .1), 'alive': np.full(s.n, .3),
             'height': -4 * (hb - .52) ** 2, 'roll': -6 * g[:, 1] ** 2, 'air': 1.0 * mv * ((np.minimum(s.air, .5) - .25) * first).sum(1), 'slip': -SLIP * ((fv[:, :, :2] ** 2).sum(2) * con).sum(1),
             'torque': -5e-6 * (tau ** 2).sum(1), 'stand': -.3 * ~mv * abs(q[:, s.qi[:12]] - QS).sum(1), 'hips': -.3 * (q[:, s.qi[::3]] ** 2).sum(1),
             'st_tilt': -.1 * s.steady * (v[:, 3:5] ** 2).sum(1), 'st_heave': -1.0 * s.steady * np.minimum((v[:, 2] - vz) ** 2, .25), 'st_acc': -2e-3 * s.steady * np.minimum((acc[:, :3] ** 2).sum(1), 400),
             'st_cmd': -.01 * s.steady * ((s.act - s.act1) ** 2).sum(1)}
        s.air[con] = 0; fall = (g[:, 2] > -.6) | (hb < .28) | (abs(q[:, 1]) > 1.8) | ~np.isfinite(v).all(1); s.t += 1; end = q[:, 0] > X0 + s.p.tread[s.mi] * (2 * s.p.nst[s.mi] - 1) + TOP + .8
        if BACK: end = q[:, 0] < -3
        out = (s.t >= s.T) | end
        rew = np.maximum(sum(R.values()), 0) * dt - 1.0 * fall; done = fall | out; i = np.where(done)[0]
        prog = (q[:, 0] - s.x0) * (-1 if BACK else 1); good = prog > .6 * abs(s.cmd[:, 0]) * s.t * dt; info = dict(fall=fall[i], lev=s.p.level[s.mi[i]], ok=(~fall & good)[i], parts={k: x.mean() for k, x in R.items()})
        mvi = mv[i]; s.lev[i] = np.clip(s.lev[i] + np.where(mvi, np.where(~fall[i] & good[i], 1, np.where(fall[i] | (prog[i] < .3 * abs(s.cmd[i, 0]) * s.t[i] * dt), -1, 0)), 0), 0, len(RISERS) - 1)
        top = i[(s.lev[i] == len(RISERS) - 1)]; s.lev[top] = np.where(s.r.random(len(top)) < .3, s.r.integers(0, len(RISERS), len(top)), s.lev[top])
        s.last = s.st.copy(); term = fall.copy(); s.reset(i); return s.obs(), rew.astype(np.float32), term, done, info

if __name__ == '__main__':
    import time
    t = time.time(); e = Env(1024); print('pool', len(e.p.models), 'models', round(time.time() - t, 1), 's, observations', e.nobs); w = []; P = {}
    falls = 0; ends = 0
    for k in range(100):
        t = time.time(); o, r, term, done, info = e.step(np.zeros((e.n, 12))); w.append(time.time() - t); falls += term.sum(); ends += done.sum()
        for a, b in info['parts'].items(): P[a] = P.get(a, 0) + b / 100
    print('standing still, 2 s: falls', falls, 'episodes ended', ends, 'finite', np.isfinite(o).all(), 'obs max', abs(o).max(0).round(1).max()); print({a: round(float(b), 3) for a, b in P.items()})
    print(f'{e.n / np.mean(w[10:]):.0f} decisions/s including rewards')
