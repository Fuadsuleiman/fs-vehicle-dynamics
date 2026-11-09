"""s06 check: Blundell & Harty Case Study 5 (sec 4.10.6, Table 4.15) solved with the s06 library:
wishbones as plane+sphere about fixed pivot axes, knuckle D,G,H as 3-distance triangle,
P,K,L and spring point C carried by Form B / Form L rigid-body constraints, strut length C-I as distance driver.
Frame of the case: x forward, y left (outboard), z up, mm (= ISO 8855 for a left wheel)."""
import numpy as np
from nc_lib import *
P_={'A':(103,350,142),'B':(-127,350,128),'C':(-12,491,104),'D':(-12,589,127),'E':(122,345,-80),
'F':(-108,345,-80),'G':(7,620,-89),'H':(-156,545,178),'I':(-15,500,540),'J':(-156,317,186),
'P':(0,678,-265),'K':(0,600,0),'L':(0,678,0)}
X={k:np.array(v,float) for k,v in P_.items()}
fixed={k:X[k] for k in 'ABEFIJ'}; names=['C','D','G','H','P','K','L']
def ps(p,a,b):
    e=(X[b]-X[a])/np.linalg.norm(X[b]-X[a]); Af=X[a]+((X[p]-X[a])@e)*e; return PlaneSphere(p,Af,e,0.0,np.linalg.norm(X[p]-Af)),Af,e
c1,AfD,eU=ps('D','A','B'); c2,_,_=ps('G','E','F')
cons=[c1,c2,Dist('D','G',np.linalg.norm(X['G']-X['D'])),Dist('D','H',np.linalg.norm(X['H']-X['D'])),Dist('G','H',np.linalg.norm(X['H']-X['G'])),
      Dist('H','J',np.linalg.norm(X['H']-X['J']))]
al,_=LinComb.coeffs({**X},'C',AfD,'D',eU); cons.append(LinComb('C',AfD,'D',eU,al))
for p in 'PKL':
    al,c=RigidB.coeffs(X,p,'G','D','H'); cons.append(RigidB(p,'G','D','H',al))
L0=np.linalg.norm(X['C']-X['I']); strut=Dist('I','C',L0); cons.append(strut)
S=System(names,cons); q=np.concatenate([X[n] for n in names]); D=S.scale()
print('n',S.n,'m',S.m,'rank at design',np.linalg.matrix_rank(S.jac(q,fixed)))
its=[]
for Ls in np.linspace(L0,L0-100,21)[1:]:
    strut.L=Ls
    for k in range(20):
        dq=np.linalg.solve(S.jac(q,fixed),-S.res(q,fixed)); q+=dq
        if np.abs(dq).max()<1e-10: break
    its.append(k+1)
Pq=S.unpack(q)
ref={'C':(-18.133,476.250,204.753),'D':(-21.721,534.604,286.696),'G':(7.0,573.629,73.084),'H':(-168.984,493.371,330.127),
     'P':(8.979,638.867,-100.494),'K':(-4.233,550.305,160.832),'L':(-1.783,628.199,164.073)}
print('Newton iterations per 5 mm strut step (zero-order predictor):',its)
for k in names: print(k,np.round(Pq[k],4),' minus ADAMS',np.round(Pq[k]-np.array(ref[k]),4))
kl0=X['L']-X['K']; kl=Pq['L']-Pq['K']
print('toe change about +z (deg): %.4f  (negative = toe-in for left wheel)'%np.degrees(np.arctan2(kl0[0]*kl[1]-kl0[1]*kl[0],kl0[:2]@kl[:2])))
a=kl0[1:];b=kl[1:]
print('rotation of spin axis about +x (deg): %.4f  (positive = outboard end up = top in = negative camber)'%np.degrees(np.arctan2(a[0]*b[1]-a[1]*b[0],a@b)))
