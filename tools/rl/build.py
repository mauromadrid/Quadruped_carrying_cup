"""B2 + Z1 for MuJoCo from the project's URDF; masses, joints and motors as in the Simscape plant (plantParams.m)."""
import os, re, numpy as np, mujoco
URDF = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'robot', 'b2z1.urdf')
LEGS = [f'{l}_{j}_joint' for l in ('FR', 'FL', 'RR', 'RL') for j in ('hip', 'thigh', 'calf')]
ARM = [f'joint{i}' for i in range(1, 7)]
JN = LEGS + ARM                                    # contract order
TMAX = np.array([200, 200, 320] * 4 + [30, 60, 30, 30, 30, 30.]); WMAX = np.array([23, 23, 14.] * 4 + [np.pi] * 6)

def build(steps=(), mu=0.6, dt=0.002, lock=None):
    """steps: list of (x0, x1, z) boxes."""
    s = open(URDF, encoding='utf-8').read()
    s = re.sub(r'<(visual|collision)\b[^>]*>(?:(?!</\1>).)*<mesh(?:(?!</\1>).)*</\1>', '', s, flags=re.S)
    s = re.sub(r'(<robot[^>]*>)', r'\1<mujoco><compiler fusestatic="false" discardvisual="true" boundinertia="1e-9" balanceinertia="true" strippath="true"/></mujoco>', s, count=1)
    sp = mujoco.MjSpec.from_string(s)
    root = sp.worldbody.first_body()
    if not root.joints: root.add_freejoint()
    for g in sp.geoms:                             # collisions: feet, calves, thighs and trunk against the ground only
        b = g.parent.name
        g.friction = [mu, 0.005, 0.0001]; g.contype = 0; g.conaffinity = 0; g.group = 3
        if b.endswith('_foot') or b.endswith('_calf') or b.endswith('_thigh') or b == root.name:
            g.contype = 1; g.conaffinity = 2
        if b.endswith('_foot'): g.name = b; g.condim = 3
    for j in sp.joints:
        if j.type == mujoco.mjtJoint.mjJNT_FREE: continue
        leg = j.name in LEGS
        j.armature = 0.1 if leg else 0.01; j.damping = [1.0 if leg else 0.5, 0, 0]; j.frictionloss = 0.5 if leg else 0.3
    for n in JN:
        a = sp.add_actuator(name=n, target=n, trntype=mujoco.mjtTrn.mjTRN_JOINT); a.set_to_motor()
    f = sp.worldbody.add_geom(name='floor', type=mujoco.mjtGeom.mjGEOM_PLANE, size=[50, 50, .1]); fl = [f]
    for x0, x1, z in steps:
        fl.append(sp.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, pos=[(x0 + x1) / 2, 0, z / 2], size=[(x1 - x0) / 2, 2, z / 2]))
    for g in fl: g.friction = [mu, 0.005, 0.0001]; g.contype = 2; g.conaffinity = 1; g.condim = 3
    for g in sp.geoms: g.solref = [0.01, 1]            # contact stiffness: closest to the Simscape runs (tune.py)
    if lock is not None:                           # arm and gripper held at these angles: part of the trunk, faster training
        for j in list(sp.joints):
            if j.name in LEGS or j.type == mujoco.mjtJoint.mjJNT_FREE: continue
            a = lock[ARM.index(j.name)] if j.name in ARM else 0.0
            b = j.parent; R = np.zeros(4); mujoco.mju_axisAngle2Quat(R, np.array(j.axis, float), a); q = np.zeros(4); mujoco.mju_mulQuat(q, np.array(b.quat, float), R); b.quat = q
            sp.delete(j)
        for x in list(sp.actuators):
            if x.name not in LEGS: sp.delete(x)
        sp.compiler.fusestatic = False
    sp.option.timestep = dt; sp.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST; sp.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    return sp

def idx(m, JN=JN):
    q = np.array([m.joint(n).qposadr[0] for n in JN]); v = np.array([m.joint(n).dofadr[0] for n in JN]); return q, v

if __name__ == '__main__':
    import time
    sp = build(); m = sp.compile(); d = mujoco.MjData(m); q, v = idx(m)
    print('mass', m.body_subtreemass[1].round(4), 'nv', m.nv, 'geoms', m.ngeom, 'root', m.body(1).name)
    print('joints', [m.joint(i).name for i in range(m.njnt)])
    qs = np.array([0, .8, -1.5] * 4 + [0.]*6); d.qpos[2] = .6; d.qpos[q] = qs
    t = time.time()
    for k in range(5000):
        d.ctrl[:] = np.clip(200 * (qs - d.qpos[q]) - 8 * d.qvel[v], -TMAX, TMAX); mujoco.mj_step(m, d)
    w = time.time() - t
    print('stands: z', d.qpos[2].round(3), 'quat', d.qpos[3:7].round(4), 'contacts', d.ncon, f'{5000 / w:.0f} steps/s single thread incl. python')
