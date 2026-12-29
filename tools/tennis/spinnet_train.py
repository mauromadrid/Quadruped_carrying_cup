# final spin network: any decision time 0.08 to 0.45 s before the hit; 200k paths
import spinnet as n,numpy as np,time
from scipy.io import savemat
t0=time.time()
def obs(P,kh,lead):n.LEAD=lead;return n.observe(P,kh)
X=[];T=[]
for c in range(20):
    s,P,kh,wf=n.make(10000)
    lead=n.rng.uniform(.08,.45,len(P));Y,ok,fr,sg=obs(P,kh,lead);X.append(n.feats(Y,ok,fr).astype(np.float32));T.append((np.c_[s[:,6:],wf]/100).astype(np.float32));del P
X=np.concatenate(X);T=np.concatenate(T);print('paths',round(time.time()-t0),'s',flush=True)
s2,P2,kh2,wf2=n.make(3000);V={}
for L in (.4,.3,.25,.2,.15,.1):V[L]=n.feats(*obs(P2,kh2,np.full(3000,L))[:3])
Xv=np.concatenate(list(V.values()));TT=np.c_[s2[:,6:],wf2];Tv=np.concatenate([TT/100]*len(V))
print('spin after the bounce, spread',np.round(wf2.std(0)),'mean',np.round(wf2.mean(0)));y,net=n.train(X,T,Xv,Tv,hid=(256,128),ep=60,bs=512,lr=2e-3)
y=y.clip(-2,2)
for i,L in enumerate(V):e=100*y[i*3000:(i+1)*3000]-TT;q=(abs(TT[:,:3]).max(1)<1);print('no spin',np.round(np.sqrt((e[q]**2).mean(0)),1),'spin',np.round(np.sqrt((e[~q]**2).mean(0)),1));print(f'FINAL lead {L:.2f} rms',np.round(np.sqrt((e**2).mean(0)),1),'median',np.round(np.median(abs(e),0),1))
W,B,mu,sd=net;savemat('spinNet6.mat',dict(W1=W[0],W2=W[1],W3=W[2],b1=B[0],b2=B[1],b3=B[2],mu=mu,sd=sd,xt=V[.25][:50],yt=y[2*3000:2*3000+50]*100,wt=TT[:50]));print(round(time.time()-t0),'s')
