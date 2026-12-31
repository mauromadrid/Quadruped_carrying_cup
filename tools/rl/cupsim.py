"""python cupsim.py NET.pt [seconds] : 48 robots on the S17 stairs in MuJoCo, moving arm with the project's own controller, cup and water.
The arm controller, cup path and water model are the project's MATLAB functions, compiled to cup/cuparm.dll (cupArmBatch.m).
env: BACK=1 way down, V speed, DR=1 position error of the state filter, NOISE=1 noise on body speed and turn rate, VAR=0 all robots nominal, MU friction, RISER step height (m), PUSH side push on the trunk (N, 0.2 s, once on the stairs)."""
import os, sys, ctypes, time, numpy as np, torch, mujoco
import env as E
from build import build, JN, LEGS, ARM, TMAX
from ppo_net import AC
ev = lambda k, d: float(os.environ.get(k, d)); N = 48; DT = .001; G = 9.81; FREE = 25.0; HERE = os.path.dirname(os.path.abspath(__file__))
DAMP = np.array([1.5, 2.5, 1.5, 1.5, 1.5, 1.5])                    # motor model 0.5 and the URDF's joint damping, as in Simscape
class CupPool:
    def __init__(s, nvar=6, seed=0):
        r = np.random.default_rng(3); s.models = []; s.nvar = nvar; h = ev('RISER', .17)
        for v in range(N):
            var = v > 0 and ev('VAR', 1) > 0; td = E.TREAD; mu = ev('MU', 0) or (r.uniform(.5, .9) if var else .6); hs = np.cumsum(h + (r.uniform(-.005, .005, 6) if var else np.zeros(6)))
            st = [(E.X0 + td * i, E.X0 + td * 11 + E.TOP - td * i, hs[i]) for i in range(6)]
            sp = build(steps=st, mu=mu, dt=DT)
            for j in list(sp.joints):
                if j.type != mujoco.mjtJoint.mjJNT_FREE and j.name not in JN: sp.delete(j)          # gripper closed
                elif j.name in ARM: j.damping = [DAMP[ARM.index(j.name)], 0, 0]
            for i, a in enumerate(sp.actuators[:12]):
                k = r.uniform(.9, 1.1) if var else 1; a.gainprm[0] = 250 * k; a.biastype = mujoco.mjtBias.mjBIAS_AFFINE; a.biasprm[1] = -250 * k; a.biasprm[2] = -6 * k; a.forcelimited = True; a.forcerange = [-TMAX[i], TMAX[i]]
            b = sp.body('gripperStator'); c = b.add_body(name='cup', pos=CUP['tcp'], mass=CUP['mass'], ipos=CUP['com'], inertia=CUP['moi'], explicitinertial=True)
            b.add_site(name='tcp', pos=CUP['tcp'])
            if var: sp.body('base_link').mass *= r.uniform(.95, 1.1)
            S, O = mujoco.mjtSensor, mujoco.mjtObj.mjOBJ_SITE
            for t in (S.mjSENS_FRAMEQUAT, S.mjSENS_FRAMEPOS, S.mjSENS_FRAMELINVEL, S.mjSENS_FRAMEANGVEL): sp.add_sensor(type=t, objtype=O, objname='tcp')
            sp.add_sensor(type=S.mjSENS_ACCELEROMETER, objtype=O, objname='tcp'); s.models.append(sp.compile())
        n = len(E.RISERS) * nvar; s.level = np.repeat(np.arange(len(E.RISERS)), nvar); s.tread = np.full(n, E.TREAD); s.nst = np.full(n, 6)
CUP = dict(l.split('=') for l in open(HERE + '/cup/params.txt').read().split('\n') if '=' in l); CUP = {k: np.array([float(x) for x in v.split()]) for k, v in CUP.items()}; CUP['mass'] = float(CUP['mass'][0]); FREE = 1e3 * float(CUP['freeboard'][0])
def rotm(q):
    w, x, y, z = q.T; return np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y), 2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x), 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], 1).reshape(-1, 3, 3)
def fly(pt, T=None, seed=1):
    torch.set_num_threads(1); r = np.random.default_rng(seed); E.Pool = CupPool; e = E.Env(N, threads=5, seed=5); c = torch.load(pt, weights_only=False); f = AC(e.nobs, 12); f.load_state_dict(c['f'])
    m = e.p.models[0]; qa = np.array([m.joint(n).qposadr[0] for n in ARM]); va = np.array([m.joint(n).dofadr[0] for n in ARM]); lib = ctypes.CDLL(HERE + '/cup/cuparm.dll'); D = ctypes.c_double; P = np.ctypeslib.ndpointer(float, flags='C')
    lib.cupArmBatch.argtypes = [D, D, D, D, P, P, P, P, P, P]; lib.cupArmBatch.restype = None; tau, rise, go, psi = np.zeros((N, 6)), np.zeros(N), np.zeros(N), np.zeros((N, 2)); V = ev('V', .2); B = E.BACK; sg = -1 if B else 1
    e.lev[:] = 6; E.RISERS = np.where(np.arange(len(E.RISERS)) == 6, ev('RISER', .17), E.RISERS); PU = ev('PUSH', 0); xp = r.uniform(1.2, 2.4, N); sp = r.choice([-1, 1], N); tp = np.full(N, 1e9); mass = np.array([mm.body_subtreemass[1] for mm in e.p.models]); e.mi[:] = 6 * e.p.nvar; yaw = r.uniform(-.05, .05, N); q = np.zeros((N, e.nq)); q[:, 0] = (3.1 if B else 0) + r.uniform(-.1, .1, N); q[:, 1] = r.uniform(-.05, .05, N); q[:, 2] = e.h(q[:, 0]) + .56
    q[:, 3] = np.cos(yaw / 2); q[:, 6] = np.sin(yaw / 2); q[:, e.qi] = E.QS; q[:, qa] = CUP['q_home']; e.st[:] = 0; e.st[:, 1:1 + e.nq] = q
    e.act[:] = 0; e.t[:] = 0; e.dr[:] = r.uniform(-1, 1, (N, 2)) * [.05, .10] * ev('DR', 0); e.cmd[:] = 0; Y = np.zeros((N, 68)); YE = np.zeros((N, 52)); er = None; U = np.zeros((N, 1, 18)); T = T or 24; xg = .3 if B else 3.0; dead = np.zeros(N, bool); L = []; ns = ev('NOISE', 1); sens = None
    Z = np.load(HERE + '/cup/ekferr_up.npz'); Z = {a: Z[a].astype(float) for a in ('p', 'ang', 'v', 'w', 'q', 'qd')}; ne = len(Z['p']); ti = r.integers(-100, 100, N) if ns else 0; ie = np.arange(N) % ne
    for k in range(int(round(T / DT))):
        q, v = e.split()
        if k % 2 == 0 and ns:                                    # what the robot believes: truth plus the recorded errors of the state filter and encoders
            j = np.clip(k // 2 + ti, 0, Z['p'].shape[1] - 1); er = {a: ns * z[ie, j] for a, z in Z.items()}
        if PU:                                                   # as a sideways speed change per step, spread over 0.2 s
            tp = np.where((tp > 1e8) & (sg * (q[:, 0] - xp) > 0) & (go > .5), k * DT, tp); h = (k * DT >= tp) & (k * DT < tp + .2); e.st[:, 1 + e.nq + 1] += h * sp * PU / mass * DT; q, v = e.split()
        if k % 20 == 0:                                          # the leg network, 50 Hz
            rest = .15 - sg * (q[:, 0] - xg); e.cmd[:, 0] = np.where((go < .5) | (rest < 0), 0, sg * np.minimum(V, np.maximum(.15, rest))); st0 = e.st; e.st = est_state(e, q, v, er, qa, va) if ns else st0; o = e.obs(False); e.st = st0
            with torch.no_grad(): e.act = np.clip(f.pi(torch.from_numpy(o)).numpy().astype(float), -4, 4)
            U[:, 0, :12] = E.QS + .25 * e.act; e.t += 1
        if sens is None:
            d = mujoco.MjData(m); sens = np.zeros((N, 16))
            for i in range(N): d.qpos[:] = q[i]; mujoco.mj_forward(m, d); sens[i] = d.sensordata
        R = rotm(sens[:, :4]); aw = np.einsum('nij,nj->ni', R, sens[:, 13:16]) - [0, 0, G]
        Y[:, 0:7] = q[:, :7]; Y[:, 7:13] = v[:, :6]; Y[:, 16:28] = q[:, e.qi]; Y[:, 28:34] = q[:, qa]; Y[:, 34:46] = v[:, e.vi]; Y[:, 46:52] = v[:, va]; Y[:, 52:65] = sens[:, :13]; Y[:, 65:68] = aw
        YE[:] = Y[:, :52]
        if ns: YE[:, :3] += er['p']; YE[:, 3:7] = qturn(q[:, 3:7], er['ang']); YE[:, 7:10] += er['v']; YE[:, 10:13] += er['w']; YE[:, 28:34] += er['q']; YE[:, 46:52] += er['qd']
        lib.cupArmBatch(float(k == 0), float(k % 2 == 0), k * DT, ev('WATER', 1), Y, YE, tau, rise, go, psi); U[:, 0, 12:] = tau
        if k % 10 == 0:
            g = E.qrot_inv(q[:, 3:7], np.tile([0, 0, -1.], (N, 1))); dead |= (g[:, 2] > -.6) | ~np.isfinite(q).all(1); L.append((k * DT, q[:, 0].copy(), 1e3 * rise, go.copy(), np.degrees(np.hypot(v[:, 3], v[:, 4])), v[:, 2].copy(), sens[:, 6].copy(), q[:, 2].copy(), sens[:, 4] - q[:, 0]))
        x, y = e.ro.rollout(e_models(e), e.data, e.st, U); e.st = x[:, -1].copy(); sens = y[:, -1].copy()
    return e, dead, L
def qturn(q, a):                                                 # q times a small body-frame turn a
    w, u = q[:, :1], q[:, 1:]; h = a / 2; z = np.concatenate([w - (u * h).sum(1, keepdims=True), u + w * h + np.cross(u, h)], 1); return z / np.linalg.norm(z, axis=1, keepdims=True)
def est_state(e, q, v, er, qa, va):
    s = e.st.copy(); a, b = s[:, 1:1 + e.nq], s[:, 1 + e.nq:1 + e.nq + e.nv]; a[:, :3] += er['p']; a[:, 3:7] = qturn(q[:, 3:7], er['ang']); b[:, :3] += er['v']; b[:, 3:6] += er['w']
    a[:, e.qi] += np.tile(er['q'], 2); b[:, e.vi] += np.tile(er['qd'], 2); return s                # encoder noise of the arm used for the legs too: same sensor model
def e_models(e): return e.p.models
if __name__ == '__main__':
    t0 = time.time(); e, dead, L = fly(sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else None); t = np.array([l[0] for l in L]); X, W, GO, TR, VZ = [np.array([l[i] for l in L]) for i in (1, 2, 3, 4, 5)]
    on = GO > .5; w = np.where(on, W, 0); mx = w.max(0); im = w.argmax(0); st = (X > .6) & (X < 2.95); arr = (X[-1] < .35) if E.BACK else (X[-1] > 2.95); sp = mx > FREE
    np.savez(sys.argv[1].replace('.pt', '_cup%s.npz' % ('down' if E.BACK else 'up')), t=t, x=X, w=W, go=GO, tr=TR, vz=VZ, dead=dead)
    print(f"{os.path.basename(sys.argv[1])} {'down' if E.BACK else 'up'}: arrived {arr.sum()}/{N}, fell {dead.sum()}, spilled {sp.sum()} | water rise max: median {np.median(mx):.1f}, 90% {np.percentile(mx, 90):.1f}, worst {mx.max():.1f} mm of {FREE:.0f} | nominal {mx[0]:.1f} | tilt rate rms {np.sqrt((TR[st] ** 2).mean()):.1f} deg/s, vertical speed {np.sqrt((VZ[st] ** 2).mean()):.2f} m/s | start of walking {t[on.argmax(0)].mean():.1f} s | took {time.time() - t0:.0f} s")
    print('  where the peaks are, x:', np.histogram(X[im, np.arange(N)], [-1, .3, .6, .9, 1.2, 1.8, 2.4, 3, 4])[0], 'edges -1 .3 .6 .9 1.2 1.8 2.4 3 4')
