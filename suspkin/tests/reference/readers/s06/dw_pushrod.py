"""s06 check: double wishbone + pushrod + rocker + rack corner in natural (point) coordinates.
ISO 8855 axes, left wheel, mm. Hardpoints are illustrative (not a real car).
Checks: DOF by rank, analytic Jacobian vs central differences, gamma vs FD, quadratic convergence,
travel sweep with predictor, link-length checksum, conditioning, det sign."""
import numpy as np, sys
sys.path.insert(0,'.')
from nc_lib import *
np.set_printoptions(precision=6,suppress=True,linewidth=150)
H={ # fixed chassis points
'LF':(120,220,110),'LR':(-130,230,100),'UF':(100,260,290),'UR':(-120,270,280),
'TI0':(70,210,140),'RA1':(-25,250,430),'RA2':(25,252,438),'DC':(0,30,470)}
M={ # moving points at design
'LBJ':(0,560,120),'UBJ':(-10,540,320),'TRO':(60,550,150),'WC':(0,600,230),'CP':(0,600,0),
'SP':(0,500,230),'PO':(-5,520,140),'PI':(0,272,488),'RD':(2,212,500)}
F={k:np.array(v,float) for k,v in H.items()}; P0={k:np.array(v,float) for k,v in M.items()}
names=list(M)
def axis_ps(p,A,B):
    e=(B-A)/np.linalg.norm(B-A); Af=A+((P0[p]-A)@e)*e; return Af,e,0.0,np.linalg.norm(P0[p]-Af)
cons=[]
for p,(a,b) in [('LBJ',('LF','LR')),('UBJ',('UF','UR'))]:
    A,e,h,R=axis_ps(p,F[a],F[b]); cons.append(PlaneSphere(p,A,e,h,R))
for i,j in [('LBJ','UBJ'),('LBJ','TRO'),('UBJ','TRO')]:
    cons.append(Dist(i,j,np.linalg.norm(P0[j]-P0[i])))
for p in ['WC','CP','SP']:
    al,c=RigidB.coeffs(P0,p,'LBJ','UBJ','TRO'); cons.append(RigidB(p,'LBJ','UBJ','TRO',al)); print('cond X (upright basis) for',p,round(c,1))
erack=np.array([0,1.,0]); tr=TieRod('TRO',F['TI0'],erack,np.linalg.norm(P0['TRO']-F['TI0'])); cons.append(tr)
eL=F['LR']-F['LF']; al,c=LinComb.coeffs(P0,'PO',F['LF'],'LBJ',eL); cons.append(LinComb('PO',F['LF'],'LBJ',eL,al)); print('cond X (lower arm)',round(c,1))
cons.append(Dist('PO','PI',np.linalg.norm(P0['PI']-P0['PO'])))
A,e,h,R=axis_ps('PI',F['RA1'],F['RA2']); cons.append(PlaneSphere('PI',A,e,h,R))
al,c=LinComb.coeffs({**P0,'A':A},'RD',A,'PI',e); cons.append(LinComb('RD',A,'PI',e,al)); print('cond X (rocker)',round(c,1))
kin=System(names,cons)
q0=np.concatenate([P0[n] for n in names])
print('unknowns n=',kin.n,' kinematic equations m=',kin.m)
J0=kin.jac(q0,F); sv=np.linalg.svd(J0,compute_uv=False)
print('max |Phi(q0)| =',np.abs(kin.res(q0,F)).max())
print('rank Phi_q =',np.linalg.matrix_rank(J0),' DOF = n - rank =',kin.n-np.linalg.matrix_rank(J0))
drv=DriverZ('WC',P0['WC'][2]); sysd=System(names,cons+[drv])
# Jacobian check by central differences
def fdjac(S,q,h=1e-5):
    Jn=np.zeros((S.m,S.n))
    for k in range(S.n):
        e_=np.zeros(S.n); e_[k]=h; Jn[:,k]=(S.res(q+e_,F)-S.res(q-e_,F))/(2*h)
    return Jn
Ja=sysd.jac(q0,F); print('max |J_analytic - J_FD| =',np.abs(Ja-fdjac(sysd,q0)).max())
# velocity and gamma check: qdot for unit heave rate; gamma vs d/dt(Phi_q qdot) by FD
nu=np.zeros(sysd.m); nu[-1]=1.0
qd=np.linalg.solve(Ja,nu)
g=sysd.gam(q0,qd,F)
hh=1e-4; gfd=-((sysd.jac(q0+hh*qd,F)-sysd.jac(q0-hh*qd,F))/(2*hh))@qd
print('max |gamma - FD| =',np.abs(g-gfd).max())
Ds=sysd.scale()
print('cond(J) unscaled %.3e  row-scaled %.3e'%(np.linalg.cond(Ja),np.linalg.cond(Ds[:,None]*Ja)))
print('motion ratio (damper length rate / WC z rate) at design:', end=' ')
Pd=sysd.unpack(qd); dvec=P0['RD']-F['DC']; print(round(-(dvec@Pd['RD'])/np.linalg.norm(dvec),4),'(compression positive)')

def newton(S,q,tol_r=1e-9,tol_x=1e-9,kmax=25,c1=1e-4,verbose=False):
    D=S.scale(); hist=[]; dx_prev=None
    for k in range(kmax):
        r=D*S.res(q,F); f=0.5*r@r
        J=S.jac(q,F); dx=np.linalg.solve(J,-S.res(q,F))
        hist.append((k,np.abs(r).max(),np.abs(dx).max()))
        if np.abs(r).max()<=tol_r and (dx_prev is not None and dx_prev<=tol_x): return q,k,hist,'OK'
        a=1.0
        for t in range(10):
            rn=D*S.res(q+a*dx,F)
            if 0.5*rn@rn<=(1-2*c1*a)*f: break
            a*=0.5
        q=q+a*dx; dx_prev=np.abs(a*dx).max()
    return q,kmax,hist,'MAX_ITER'
# quadratic convergence from a crude start: design point with WC driven to +25 mm, no predictor
drv.z=P0['WC'][2]+25.0
q,k,hist,st=newton(sysd,q0.copy())
print('Newton from design for +25 mm step (no predictor):',st)
for hh_ in hist: print('  it %d  max|scaled res| %.3e  max|dq| %.3e'%hh_)
# sweep with predictor: compare zero-order, first-order and second-order predictor
def sweep(order,h=5.0,zs=np.arange(5,41,5)):
    q=q0.copy(); its=[]
    for z in zs:
        drv.z=P0['WC'][2]+z-h; Jc=sysd.jac(q,F); nu=np.zeros(sysd.m); nu[-1]=1.0
        qd=np.linalg.solve(Jc,nu); qdd=np.linalg.solve(Jc,sysd.gam(q,qd,F))
        qp=q.copy()
        if order>=1: qp+=h*qd
        if order>=2: qp+=0.5*h*h*qdd
        drv.z=P0['WC'][2]+z; q,k,hist,st=newton(sysd,qp); its.append(k)
    return q,its
for o in (0,1,2):
    qe,its=sweep(o); print('predictor order',o,'Newton iterations per 5 mm step:',its)
# checksum of link lengths at +40 mm
Pq={**F,**sysd.unpack(qe)}
errs=[abs(np.linalg.norm(Pq[c.j]-Pq[c.i])-c.L) for c in cons if isinstance(c,Dist)]
print('max link length error at +40 mm (mm): %.2e'%max(errs))
# det sign / conditioning along a long sweep to find travel limit
q=q0.copy(); last=None
for z in np.arange(2,201,2.0):
    drv.z=P0['WC'][2]+z; Jc=sysd.jac(q,F); nu=np.zeros(sysd.m); nu[-1]=1
    q,k,hist,st=newton(sysd,q+2.0*np.linalg.solve(Jc,nu))
    Js=sysd.scale()[:,None]*sysd.jac(q,F); d=np.sign(np.linalg.det(Js)); c=np.linalg.cond(Js)
    if st!='OK' or (last is not None and d!=last) or z%40==0: print('z=%5.1f  iters %d  status %s  cond %.2e  sign(det) %+d'%(z,k,st,c,d))
    if st!='OK': break
    last=d
