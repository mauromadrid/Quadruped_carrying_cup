# Spin of the ball from its path: least squares (physics, nominal constants) against a small network.
# Table frame as spinobs.py. 100 Hz camera, 45 ms late, noise .002+.003 R^2, 5 % lost frames. Decision LEAD s before the hit plane x=-0.6.
import numpy as np,sys,time
rng=np.random.default_rng(int(sys.argv[2]) if len(sys.argv)>2 else 0); LEAD=float(sys.argv[1]) if len(sys.argv)>1 else .25
KD,KM,r,MU,EN,H,L=.13,.0036,.02,.25,.87,.76,2.74
cam=np.array([-1.35+.40,-.45,.546+.24])   # robot 1.35 m from the table, its body up to 0.2 m further forward
g=np.array([0,0,-9.81]);h=.005;NS=260;PRI=np.r_[[.5]*3,[3.]*3,[90.]*3]
def acc(v,w,kd,km):return g-kd*np.linalg.norm(v,axis=1,keepdims=True)*v+km*np.cross(w,v)
def sim(s,kd,km,mu,en,K=NS):
    # returns position at steps 0..K-1 (N,K,3), step of the bounce, state at each step for x crossing
    p,v,w=s[:,:3].copy(),s[:,3:6].copy(),s[:,6:].copy();N=len(s);P=np.empty((N,K,6));nb=np.zeros(N,int)
    for k in range(K):
        P[:,k,:3]=p;P[:,k,3:]=v
        vm=v+.5*h*acc(v,w,kd,km);p1=p+h*vm;v1=v+h*acc(vm,w,kd,km)
        hit=(p1[:,2]<H+r)&(v1[:,2]<0)&(p[:,0]>0)&(p[:,0]<L)&(p[:,2]>=H+r-.05)
        if hit.any():
            i=np.where(hit)[0];a=((p[i,2]-H-r)/(p[i,2]-p1[i,2]))[:,None].clip(0,1);pb=p[i]+a*(p1[i]-p[i]);vb=v[i]+a*(v1[i]-v[i]);wb=w[i]
            vT=np.stack([vb[:,0]-r*wb[:,1],vb[:,1]+r*wb[:,0],0*vb[:,0]],1);n=np.linalg.norm(vT,axis=1)
            A=np.minimum(mu[i,0]*(1+en[i,0])*abs(vb[:,2])/np.maximum(n,1e-9),.4)[:,None];dv=-A*vT;va=vb+dv;va[:,2]=-en[i,0]*vb[:,2]
            wa=wb+1.5/r*np.stack([dv[:,1],-dv[:,0],0*n],1);t2=(1-a)*h;p1[i]=pb+t2*va;v1[i]=va+t2*acc(va,wa,kd[i],km[i]);w1=w.copy();w1[i]=wa;w=w1;nb[i]+=1
        p,v=p1,v1
    return P,nb,w
def make(N):
    out=[];M=0
    while M<N:
        n=3*N;sp=rng.uniform(4,8.5,n);el=np.radians(rng.uniform(-8,22,n));az=np.arctan2(rng.uniform(-.6,.6,n),2.5);w=rng.uniform(-1,1,(n,3))*np.array([50,150,150])
        w*=np.where(rng.random(n)<.3,0,np.where(rng.random(n)<.5,rng.random(n),1))[:,None]     # 30 % without spin, 35 % weaker
        z0=H+.4;s=np.c_[np.full(n,2.24),rng.uniform(-.5,.5,n),np.full(n,z0),-sp*np.cos(el)*np.cos(az),sp*np.cos(el)*np.sin(az),sp*np.sin(el),w]
        c=[X*(1+q*rng.standard_normal((n,1)).clip(-2,2)) for X,q in ((KD,.05),(KM,.10),(MU,.12),(EN,.015))]
        P,nb,wf=sim(s,*c);ok=(P[:,:,0]<-.6).any(1)&(nb==1);kh=np.argmax(P[:,:,0]<-.6,1);zh=P[np.arange(n),kh,2];ok&=(zh>.55)&(zh<1.3)
        i=np.where(ok)[0];out.append((s[i],P[i],kh[i],wf[i]));M+=len(i)
    return [np.concatenate([o[j] for o in out])[:N] for j in range(4)]
F=45                                                     # last frames used
def observe(P,kh):
    N=len(P);kd=np.floor((kh*h-LEAD-.045)/.01).astype(int);fr=np.maximum(kd,0)[:,None]-np.arange(F)[::-1][None]   # frame numbers (100 Hz)
    ok=(fr>=0)&(rng.random(fr.shape)>.05);X=P[np.arange(N)[:,None],np.maximum(fr,0)*2,:3];R=np.linalg.norm(X-cam-rng.uniform(0,.2,(N,1,1))*np.array([1,0,0]),axis=2);sg=.002+.003*R**2
    return X+sg[...,None]*rng.standard_normal(X.shape),ok,fr,sg
def lsq(Y,ok,fr,sg,it=6,wy=0.):
    N=len(Y);o=[np.full((N,1),c) for c in (KD,KM,MU,EN)]
    m=np.c_[np.full(N,2.24),np.zeros(N),np.full(N,H+.4),np.full(N,-5.),np.zeros(N),np.full(N,.7),np.zeros((N,3))]
    pr=np.r_[[.02,.6,.02],[1.5,1.5,1.5],[30,90,90.]];x=m.copy();x[:,7]=wy;d=np.r_[[1e-3]*3,[1e-2]*3,[2.]*3];W=(ok/sg)
    def res(x,sc=1):
        P,_,_=sim(x,*o,K=NS);return ((Y-P[np.arange(N)[:,None],np.maximum(fr,0)*2,:3])*W[...,None]).reshape(N,-1)
    lam=np.ones(N)*1.;f=res(x);c=(f**2).sum(1)+(((x-m)/pr)**2).sum(1)
    for k in range(it*2):
        J=np.stack([(res(x+np.eye(9)[i]*d[i])-f)/d[i] for i in range(9)],2)
        A=np.einsum('nij,nik->njk',J,J)+np.diag(1/pr**2);b=-np.einsum('nij,ni->nj',J,f)-(x-m)/pr**2
        A2=A+lam[:,None,None]*np.einsum('njj->nj',A)[:,:,None]*np.eye(9);dx=np.linalg.solve(A2,b[...,None])[...,0];xn=x+dx;fn=res(xn);cn=(fn**2).sum(1)+(((xn-m)/pr)**2).sum(1)
        g_=cn<c;x[g_]=xn[g_];f[g_]=fn[g_];c[g_]=cn[g_];lam=np.where(g_,lam*.2,lam*5).clip(1e-6,1e4)
    return x,c
def lsq3(Y,ok,fr,sg):
    # three starts in top/back spin (the bounce makes local minima), best cost wins, spin kept within the launcher's range
    best=None
    for wy in (-90.,0.,90.):
        x,c=lsq(Y,ok,fr,sg,wy=wy)
        if best is None:best=[x.copy(),c.copy()]
        else:i=c<best[1];best[0][i]=x[i];best[1][i]=c[i]
    best[0][:,6:]=best[0][:,6:].clip([-50,-150,-150],[50,150,150]);return best[0]
def feats(Y,ok,fr):
    Z=(Y-np.array([.9,0,1.]))*np.array([1,1.5,3]);return np.concatenate([(Z*ok[...,None]).reshape(len(Y),-1),ok.astype(float),(fr[:,-1:]*.01)],1)
def train(X,T,Xv,Tv,hid=(256,128),ep=60,bs=256,lr=1e-3):
    sz=[X.shape[1],*hid,T.shape[1]];mu,sd=X.mean(0),X.std(0)+1e-3;X=((X-mu)/sd).astype(np.float32);Xv=((Xv-mu)/sd).astype(np.float32);T=T.astype(np.float32)
    W=[(rng.standard_normal((a,b))*np.sqrt(2/a)).astype(np.float32) for a,b in zip(sz,sz[1:])];B=[np.zeros(b,np.float32) for b in sz[1:]];Q=W+B;m=[0*q for q in Q];v=[0*q for q in Q];n=0
    def fwd(x):
        a=[x]
        for i in range(len(W)):x=x@W[i]+B[i];x=np.maximum(x,0) if i<len(W)-1 else x;a.append(x)
        return a
    st=int(np.ceil(len(X)/bs))*ep
    for e in range(ep):
        pm=rng.permutation(len(X))
        for j in range(0,len(X),bs):
            i=pm[j:j+bs];a=fwd(X[i]);d=2*(a[-1]-T[i])/len(i);gW=[0]*len(W);gB=[0]*len(W)
            for l in reversed(range(len(W))):
                gW[l]=a[l].T@d;gB[l]=d.sum(0);d=(d@W[l].T)*(a[l]>0) if l else None
            n+=1;q=lr*.5*(1+np.cos(np.pi*n/st))
            for k,gk in enumerate(gW+gB):
                m[k]=.9*m[k]+.1*gk;v[k]=.999*v[k]+.001*gk*gk;Q[k]-=(q*(m[k]/(1-.9**n))/(np.sqrt(v[k]/(1-.999**n))+1e-8)).astype(np.float32)
        if e%15==14:print(f'  epoch {e+1}: test rms {np.sqrt(((fwd(Xv)[-1]-Tv)**2).mean(0))*100}',flush=True)
    return fwd(Xv)[-1],(W,B,mu,sd)
if __name__=='__main__':
    t0=time.time();s,P,kh,wf=make(60000);Y,ok,fr,sg=observe(P,kh);s2,P2,kh2,wf2=make(600);Y2,ok2,fr2,sg2=observe(P2,kh2);print(f'LEAD {LEAD}: paths made',round(time.time()-t0),'s; frames used median',np.median(ok2.sum(1)))
    rms=lambda e:np.round(np.sqrt((e**2).mean(0)),1);md=lambda e:np.round(np.median(abs(e),0),1)
    print('no estimate  rms',rms(s2[:,6:]))
    x=lsq3(Y2,ok2,fr2,sg2);e=x[:,6:]-s2[:,6:];print('least squares rms',rms(e),'median',md(e),round(time.time()-t0),'s')
    y,net=train(feats(Y,ok,fr),s[:,6:]/100,feats(Y2,ok2,fr2),s2[:,6:]/100);y=y.clip([-.5,-1.5,-1.5],[.5,1.5,1.5]);e2=100*y-s2[:,6:];print('network       rms',rms(e2),'median',md(e2),round(time.time()-t0),'s')
    print('mean of both  rms',rms((e+e2)/2));np.savez(f'net_{LEAD}.npz',*net[0],*net[1],mu=net[2],sd=net[3])
