"""python evalp.py runs/NAME.pt [video.mp4] [n] : the trained policy without exploration on stairs like S17 (0.17 m, tread 0.28 m) and on the varied ones."""
import sys, numpy as np, torch, mujoco
import env as E
from ppo_net import AC
torch.set_num_threads(2)
c = torch.load(sys.argv[1], weights_only=False); vid = sys.argv[2] if len(sys.argv) > 2 else None; n = int(sys.argv[3]) if len(sys.argv) > 3 else 96
def run(level, nominal, v=float(__import__("os").environ.get("V", .4)), T=int(__import__('os').environ.get('T', 900)), frames=False):
    e = E.Env(n, threads=3, seed=5); f = AC(e.nobs, 12); f.load_state_dict(c['f']); r = np.random.default_rng(1); e.reset = lambda i: None       # no resets: every robot runs once
    e.lev[:] = level; e.mi = level * e.p.nvar + (np.zeros(n, int) if nominal else r.integers(1, e.p.nvar // 2, n)); e.t[:] = 0; k = np.arange(n)
    q = np.zeros((n, e.nq)); yaw = r.uniform(-.05, .05, n); q[:, 0] = r.uniform(-.3, .1, n); q[:, 1] = r.uniform(-.1, .1, n); 
    if E.BACK: q[:, 0] = E.X0 + e.p.tread[e.mi] * (e.p.nst[e.mi] - 1) + r.uniform(.6, 1.0, n)
    q[:, 2] = e.h(q[:, 0]) + .56; q[:, 3] = np.cos(yaw / 2); q[:, 6] = np.sin(yaw / 2); q[:, e.qi] = E.QS
    e.st[:] = 0; e.st[:, 1:1 + e.nq] = q; e.cmd[:] = 0; e.cmd[:, 0] = -v if E.BACK else v; e.lag[:] = 1; e.kick = 0; e.dr[:] = r.uniform(-1, 1, (n, 2)) * [.05, .10] * float(__import__('os').environ.get('DR', 0)); e.act[:] = 0; e.v1[:] = 0; e.air[:] = 0; dead = np.zeros(n, bool); L = {x: [] for x in 'x wr vz ax tq pw live tilt'.split()}; Q = []; SH = []; WL = []; o = e.obs(True)
    xt = E.X0 + e.p.tread[e.mi] * e.p.nst[e.mi] + .45
    for t in range(T):
        with torch.no_grad(): a = f.pi(torch.from_numpy(o)).numpy().astype(float)
        v0 = e.split()[1][:, :3].copy(); y = {}; ro = e.ro.rollout
        o, _, term, _, _ = e.step(a); q, w = e.split(); dead |= term; SH.append(e.shin.any(1) & ~dead); WL.append(e.wall.any(1) & ~dead); up = q[:, 0] < E.X0 - .45 if E.BACK else q[:, 0] > xt; g = E.qrot_inv(q[:, 3:7], np.tile([0, 0, -1.], (n, 1)))
        u = np.clip(250 * (E.QS + .25 * e.act - q[:, e.qi]) - 6 * w[:, e.vi], -E.TMAX[:12], E.TMAX[:12])
        for x, y in zip(L, (q[:, 0].copy(), np.degrees(np.hypot(w[:, 3], w[:, 4])), w[:, 2].copy(), np.linalg.norm(w[:, :3] - v0, axis=1) / .02, abs(u).max(1), abs(u * w[:, e.vi]).sum(1), ~dead & ~up & (q[:, 0] < xt if E.BACK else q[:, 0] > E.X0 - .4), np.degrees(abs(np.arcsin(np.clip(g[:, 1], -1, 1)))))): L[x].append(y)
        if frames: Q.append(q[0].copy())
        e.cmd[:, 0] = np.where(q[:, 0] < E.X0 - .75, 0, -v) if E.BACK else np.where(q[:, 0] > xt + .3, 0, v)
    L = {x: np.array(y) for x, y in L.items()}; m = L['live']; top = ((L['x'].min(0) < E.X0 - .45) if E.BACK else (L['x'].max(0) > xt)) & ~dead; rms = lambda z: np.sqrt((z[m] ** 2).mean()) if m.any() else np.nan
    print(f'riser {E.RISERS[level] * 100:.0f} cm {"nominal" if nominal else "varied "} v {v}: on top {top.sum()}/{n}, fell {dead.sum()} | on the stairs: tilt rate rms {rms(L["wr"]):.0f} deg/s, vertical speed rms {rms(L["vz"]):.2f} m/s, acceleration rms {rms(L["ax"]):.1f} m/s2, roll rms {rms(L["tilt"]):.1f} deg, largest torque (95%) {np.percentile(L["tq"][m], 95) if m.any() else 0:.0f} Nm, mechanical power {L["pw"][m].mean() if m.any() else 0:.0f} W', flush=True)
    print(f'    shin on a step edge: {100 * np.mean(np.array(SH)[m]):.1f} % of the time on the stairs, a foot against the front of a step: {100 * np.mean(np.array(WL)[m]):.1f} %')
    return e, Q
if __name__ == '__main__':
    print(sys.argv[1], 'update', c['it'], 'level', round(float(np.mean(c['lev'])), 2))
    if '-q' not in sys.argv: run(0, True); run(3, False); run(6, False)
    e, Q = run(6, True, frames=True)
    if vid:
        import imageio.v2 as im
        m = e.p.models[6 * e.p.nvar]; m.vis.global_.offwidth = 960; m.vis.global_.offheight = 544; d = mujoco.MjData(m)
        for g in range(m.ngeom):                       # narrower stairs so the feet are seen, colours, light
            w0 = m.geom_bodyid[g] == 0
            if w0 and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX: m.geom_size[g, 1] = .7
            m.geom_rgba[g] = [.75, .8, .85, 1] if w0 and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_PLANE else [.55, .65, .8, 1] if w0 else [.9, .45, .15, 1] if m.body(m.geom_bodyid[g]).name.endswith('foot') else [.25, .27, .3, 1]
        m.vis.headlight.ambient[:] = .45; m.vis.headlight.diffuse[:] = .6; R = mujoco.Renderer(m, 544, 960); o = mujoco.MjvOption(); o.geomgroup[:] = 1; cam = mujoco.MjvCamera(); cam.azimuth, cam.elevation, cam.distance = 75, -10, 3.4
        with im.get_writer(vid, fps=25, macro_block_size=16) as w:
            for q in Q[::2]: d.qpos[:] = q; mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d); cam.lookat[:] = q[:3]; R.update_scene(d, cam, o); w.append_data(R.render())
        S = []
        for t in np.linspace(60, 420, 6).astype(int): d.qpos[:] = Q[t]; mujoco.mj_kinematics(m, d); cam.lookat[:] = Q[t][:3]; R.update_scene(d, cam, o); S.append(R.render()[::2, ::2])
        im.imwrite(vid[:-4] + '.png', np.vstack([np.hstack(S[:3]), np.hstack(S[3:])]))
