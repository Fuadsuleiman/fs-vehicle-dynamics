"""MMS-style exact test for a point-coordinate distance-constraint solver (demo for the notes).
Manufactured motion: upright is a rigid body with an analytic pose R(s), d(s); chassis link
lengths become analytic functions L_i(s) (the 'source terms'); driver z_LBJ = zhat(s).
"""
import numpy as np
np.set_printoptions(precision=3)
def Rx(a):c,s=np.cos(a),np.sin(a);return np.array([[1,0,0],[0,c,-s],[0,s,c]])
def Ry(a):c,s=np.cos(a),np.sin(a);return np.array([[c,0,s],[0,1,0],[-s,0,c]])
def Rz(a):c,s=np.cos(a),np.sin(a);return np.array([[c,-s,0],[s,c,0],[0,0,1]])
# chassis points (mm, ISO, left wheel)
LF,LR=np.array([100.,200,150]),np.array([-150.,220,140])
UF,UR=np.array([80.,300,350]),np.array([-120.,310,345])
TRI=np.array([60.,250,200])
# design upright points
P0={'LBJ':np.array([0.,600,130]),'UBJ':np.array([-10.,570,370]),'TRO':np.array([70.,590,200])}
WC0=np.array([0.,640,260])
def pose(s):  # manufactured smooth pose; s in mm of travel, |s|<=40
    a=s/40.0
    R=Rz(0.004*np.sin(1.3*a)+0.002*a)@Ry(0.003*np.cos(0.7*a))@Rx(-0.02*a+0.006*a*a)
    d=np.array([1.5*np.sin(0.9*a),-3.0*a*a+2.0*a,s])
    return R,d
def qhat(s):
    R,d=pose(s);c=WC0
    return np.concatenate([R@(P0[k]-c)+c+d for k in('LBJ','UBJ','TRO')])
links=[('LBJ',LF),('LBJ',LR),('UBJ',UF),('UBJ',UR),('TRO',TRI)]
idx={'LBJ':0,'UBJ':3,'TRO':6}
inner=[('UBJ','LBJ'),('TRO','LBJ'),('TRO','UBJ')]
def lengths(s):  # analytic 'source term': link lengths along the manufactured motion
    q=qhat(s);P={k:q[i:i+3] for k,i in idx.items()}
    return [np.dot(P[k]-a,P[k]-a) for k,a in links],[np.dot(P[a]-P[b],P[a]-P[b]) for a,b in inner],qhat(s)[2]
def Phi(q,s,L):
    Lc,Li,z=L;P={k:q[i:i+3] for k,i in idx.items()};r=[]
    for (k,a),L2 in zip(links,Lc): r.append((np.dot(P[k]-a,P[k]-a)-L2)/(2*np.sqrt(L2)))
    for (a,b),L2 in zip(inner,Li): r.append((np.dot(P[a]-P[b],P[a]-P[b])-L2)/(2*np.sqrt(L2)))
    r.append(P['LBJ'][2]-z);return np.array(r)
def Jac(q,s,L,bug=0.0):
    Lc,Li,z=L;P={k:q[i:i+3] for k,i in idx.items()};J=np.zeros((9,9));row=0
    for (k,a),L2 in zip(links,Lc): J[row,idx[k]:idx[k]+3]=(P[k]-a)/np.sqrt(L2);row+=1
    for (a,b),L2 in zip(inner,Li):
        g=(P[a]-P[b])/np.sqrt(L2);J[row,idx[a]:idx[a]+3]=g;J[row,idx[b]:idx[b]+3]=-g;row+=1
    J[8,2]=1.0;J[0,0]*=(1+bug);return J
def newton(q,s,L,bug=0.0,tol=1e-12,kmax=40):
    hist=[]
    for k in range(kmax):
        dq=np.linalg.solve(Jac(q,s,L,bug),-Phi(q,s,L));q=q+dq;hist.append(np.abs(dq).max())
        if np.abs(Phi(q,s,L)).max()<tol and hist[-1]<tol:break
    return q,hist
# 1) sweep with step h, previous-solution predictor; compare with exact manufactured solution
def sweep(h,bug=0.0):
    ss=np.arange(0,40+1e-9,h);q=qhat(0.0);err=0;its=[]
    for s in ss[1:]:
        q,hist=newton(q,s,lengths(s),bug);err=max(err,np.abs(q-qhat(s)).max());its.append(len(hist))
    return err,its,hist
for h in(5,2.5):
    e,its,hist=sweep(h);print(f"h={h}: max |q-qhat| = {e:.2e} mm, Newton its/step {min(its)}-{max(its)}")
e,its,hist=sweep(5,bug=0.05)
print(f"Jacobian bug 5% in one entry: max |q-qhat| = {e:.2e} mm, its/step {min(its)}-{max(its)}; last step ratios",
      np.array([hist[i+1]/hist[i] for i in range(len(hist)-1)][:6]))
# 2) derivative output by central FD: camber-like angle of UBJ-LBJ in y-z plane vs s, at s=20
def ang(q):v=q[3:6]-q[0:3];return np.degrees(np.arctan2(v[1],v[2]))
def ang_exact_der(s,eps=1e-4):  # derivative from manufactured motion, Richardson-free via complex? use tiny central diff on qhat in extended precision
    import mpmath as mp
    mp.mp.dps=40
    f=lambda t: mp.atan2(*(lambda v:(v[1],v[2]))([mp.mpf(x) for x in (qhat(float(t))[3:6]-qhat(float(t))[0:3])]))
    return None
s0=20.0
def solve_at(s):
    q,_=newton(qhat(s)+0.3,s,lengths(s));return q
hs=[4,2,1,0.5,0.25]
D=[(ang(solve_at(s0+h))-ang(solve_at(s0-h)))/(2*h) for h in hs]
# exact derivative of the manufactured angle by high-order FD on the analytic qhat (step 1e-3, 5-point)
e=1e-2;exact=(-ang(qhat(s0+2*e))+8*ang(qhat(s0+e))-8*ang(qhat(s0-e))+ang(qhat(s0-2*e)))/(12*e)
err=[d-exact for d in D]
print("FD derivative errors:",["%.3e"%x for x in err])
print("observed order p_hat:",["%.3f"%(np.log(abs(err[i]/err[i+1]))/np.log(2)) for i in range(len(err)-1)])
# 3) Richardson/GCI without exact solution, three finest steps
f3,f2,f1=D[-3],D[-2],D[-1];r=2
ph=np.log((f3-f2)/(f2-f1))/np.log(r);fb=f1+(f1-f2)/(r**ph-1);GCI=1.25/(r**2-1)*abs(f2-f1)
print(f"3-grid p_hat={ph:.3f}, RE estimate err={f1-fb:.3e} (true {f1-exact:.3e}), GCI(Fs=1.25,p=2)={GCI:.3e}")
