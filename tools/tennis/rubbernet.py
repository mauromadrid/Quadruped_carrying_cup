import numpy as np
exec(open('realwork/final.py').read().split("print('racket:")[0])
i=2; X,Y=canon(rd('train',i)); Xt,Yt=canon(rd('test',i)); J=[0,1,3]; O=[0,1,3]     # slip speed, normal speed, spin across -> their changes
f=train(X[:,J],Y[:,O],hid=32,ep=600); e=f(Xt[:,J])-Yt[:,O]; c=(X[:,4]@Y[:,4])/(X[:,4]@X[:,4]); cx=(X[:,2]@Y[:,2])/(X[:,2]@X[:,2])
print('unseen: speed',np.sqrt((e[:,:2]**2).sum(1).mean()).round(3),'spin across',(k*np.sqrt((e[:,2]**2).mean())).round(1),'| damping about normal',c.round(2),'rest',(k*np.std(Yt[:,4]-c*Xt[:,4])).round(1),'| along slip',cx.round(2),'rest',(k*np.std(Yt[:,2]-cx*Xt[:,2])).round(1))
print('shell law dw_y + dv_x (0 expected) rms',(np.std(Yt[:,3]+Yt[:,0])).round(3),'mean',np.mean(Yt[:,3]+Yt[:,0]).round(3))
g=dict(zip(f.__code__.co_freevars,[q.cell_contents for q in f.__closure__])); Q=g['Q']; lo,hi=np.percentile(X[:,J],[1,99],axis=0)
savemat('stage/rubber/paddleNetWeights.mat',dict(W1=Q[0].T,W2=Q[1].T,W3=Q[2].T,b1=Q[3],b2=Q[4],b3=Q[5],mu=g['mu'],sd=g['sd'],lo=lo,hi=hi,Xt=Xt,Yt=Yt)); print('range',lo.round(2),hi.round(2))
