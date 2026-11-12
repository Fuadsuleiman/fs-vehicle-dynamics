"""s06 reference implementation of the Solver section's Algorithm N (Newton with backtracking,
Garwick exit, status codes, link checksum, LM fallback) and Algorithm C (continuation with
step control).  Runs the checks quoted in the section:
  1. illustrative pushrod corner (dw_pushrod.py geometry): cold +25 mm step, convergence ratios
  2. continuation with step control up to the rocker over-centre fold (status TRAVEL_LIMIT)
  3. geometric contact-point driver: Jacobian and gamma against finite differences
  4. closed-form oracle (Dixon Points2SHP / Points3S + perch) against Newton, LBJ-height driven
  5. redundant constraint: rank by SVD and pivoted QR, least-squares Newton
  6. Haug Ex 4.3.1 three cases, Nocedal T1 (11.30) and Powell (11.41) with statuses
  7. column-normalised condition numbers of the rigid-body bases
"""
import numpy as np, scipy.linalg as sla
exec(open('dw_pushrod.py', encoding="utf-8").read().split('# quadratic convergence')[0])

TOL_R=1e-10; TOL_X=1e-10; TOL_G=1e-6; CHECK=1e-9; KMAX=25; C1=1e-4; NTRIAL=10

def newton(S,q,F,tol_r=TOL_R,tol_x=TOL_X,kmax=KMAX,lsq=False,log=None):
    D=S.scale(); dprev=None; q=q.copy()
    for k in range(kmax):
        Phi=S.res(q,F); r=D*Phi; f=0.5*r@r; J=S.jac(q,F); Js=D[:,None]*J
        try:
            dq=np.linalg.lstsq(Js,-r,rcond=None)[0] if lsq else np.linalg.solve(J,-Phi)
        except np.linalg.LinAlgError:
            return q,k,'SINGULAR_JACOBIAN'
        nd=np.abs(dq).max()
        if log is not None: log.append((k,np.abs(r).max(),nd))
        if np.abs(r).max()<=tol_r and nd<=tol_x: return q+dq,k+1,'OK'
        if dprev is not None and nd<TOL_G and nd>=dprev:          # Garwick: round-off floor
            return q,k,'OK' if np.abs(r).max()<=CHECK else 'ACCURACY_LOST'
        a=1.0; ok=False
        for t in range(NTRIAL):
            rn=D*S.res(q+a*dq,F)
            if 0.5*rn@rn<=(1-2*C1*a)*f: ok=True; break
            a*=0.5
        if not ok:
            return lm(S,q,F,k,kmax,log)
        q=q+a*dq; dprev=nd if a==1.0 else None
    return q,kmax,'NOT_CONVERGED'

def lm(S,q,F,k0,kmax,log=None):
    D=S.scale(); lam=None
    for k in range(k0,kmax):
        r=D*S.res(q,F); Js=D[:,None]*S.jac(q,F); g=Js.T@r; H=Js.T@Js
        if lam is None: lam=1e-3*np.diag(H).max()
        if np.abs(r).max()<=TOL_R: return q,k,'OK'
        if np.linalg.norm(g)<=1e-12*max(1,np.linalg.norm(r))*np.linalg.norm(Js) and np.abs(r).max()>CHECK:
            return q,k,'NO_SOLUTION'
        for t in range(30):
            dq=np.linalg.solve(H+lam*np.diag(np.diag(H)+1e-300),-g)
            rn=D*S.res(q+dq,F); pred=0.5*r@r-0.5*np.sum((r+Js@dq)**2); ared=0.5*r@r-0.5*rn@rn
            rho=ared/pred if pred>0 else -1
            if rho>1e-4: q=q+dq; lam=lam/3 if rho>0.75 else lam; break
            lam*=4
        else: return q,k,'NO_SOLUTION'
        if log is not None: log.append((k,np.abs(D*S.res(q,F)).max(),np.abs(dq).max(),'LM'))
    return q,kmax,'NOT_CONVERGED'

def checksum(q,S,F):
    P={**F,**S.unpack(q)}
    return max(abs(np.linalg.norm(P[c.j]-P[c.i])-c.L) for c in S.cons if isinstance(c,Dist))

print('\n=== 1. cold +25 mm step with Algorithm N')
drv.z=P0['WC'][2]+25; lg=[]; q,k,st=newton(sysd,q0,F,log=lg)
for i,(kk,rr,dd) in enumerate(lg):
    rat='' if i==0 else '  |dq_k|/|dq_k-1|^2 = %.3e'%(dd/lg[i-1][2]**2)
    print('it %d  max|D Phi| %.3e mm  max|dq| %.3e mm%s'%(kk,rr,dd,rat))
print('status',st,'iterations',k,'link checksum %.1e mm'%checksum(q,sysd,F))

print('\n=== 2. continuation (Algorithm C) in z_WC, h0 = 5 mm, target 3 iterations')
def predict(S,q,h,order=2):
    J=S.jac(q,F); nu=np.zeros(S.m); nu[-1]=1.0
    qd=np.linalg.solve(J,nu); qdd=np.linalg.solve(J,S.gam(q,qd,F))
    return q+h*qd+(0.5*h*h*qdd if order==2 else 0), qd
q=q0.copy(); z=0.0; h=5.0; HMIN=1e-3; HMAX=10.0; out=[]
while z<60:
    qp,qd=predict(sysd,q,h); drv.z=P0['WC'][2]+z+h
    qn,k,st=newton(sysd,qp,F)
    jump=np.abs(qn-qp).max()
    if st=='OK' and checksum(qn,sysd,F)<=CHECK and jump<=max(1.0,0.2*h*np.abs(qd).max()):
        d=np.sign(np.linalg.det(sysd.scale()[:,None]*sysd.jac(qn,F)))
        out.append((z+h,h,k,np.linalg.cond(sysd.scale()[:,None]*sysd.jac(qn,F)),d))
        q=qn; z+=h; h=min(HMAX,h*1.5) if k<=2 else (h*0.5 if k>=5 else h)
    else:
        h*=0.5
        if h<HMIN: print('stop at z = %.4f mm: TRAVEL_LIMIT (last attempt status %s, h < %.0e mm)'%(z,st,HMIN)); break
for row in out[::max(1,len(out)//12)]+out[-3:]: print('z %8.4f  h %.4f  its %d  cond_s %.3e  sign det %+d'%row)
drv.z=P0['WC'][2]+41.0; qx,k,st=newton(sysd,q,F); print('direct solve at z = +41 mm from the last point:',st,'after',k,'its; max|D Phi| = %.3e mm'%np.abs(sysd.scale()*sysd.res(qx,F)).max())

print('\n=== 3. geometric contact-point driver z_WC - R sqrt(1-u_z^2)')
class DriverCPgeo:
    def __init__(s,wc,sp,Ls,R,z): s.wc,s.sp,s.Ls,s.R,s.z=wc,sp,Ls,R,z; s.m=1
    def uz(s,P): return (P[s.sp][2]-P[s.wc][2])/s.Ls
    def res(s,P): u=s.uz(P); return np.array([P[s.wc][2]-s.R*np.sqrt(1-u*u)-s.z])
    def jac(s,P):
        u=s.uz(P); c=s.R*u/(s.Ls*np.sqrt(1-u*u)); return {s.wc:np.array([[0,0,1-c]]), s.sp:np.array([[0,0,c]])}
    def gam(s,P,V):
        u=s.uz(P); ud=(V[s.sp][2]-V[s.wc][2])/s.Ls; return np.array([-s.R*(1-u*u)**-1.5*ud*ud])
    def scale(s): return np.ones(1)
Ls=np.linalg.norm(P0['SP']-P0['WC']); dcp=DriverCPgeo('WC','SP',Ls,230.0,0.0)
S3=System(names,cons+[dcp])
# move off design so u_z != 0: solve with z_WC driver at +20 mm first
drv.z=P0['WC'][2]+20; q20,_,_=newton(sysd,q0,F); dcp.z=dcp.res({**F,**S3.unpack(q20)})[0]+dcp.z
def fdjac(S,q,h=1e-5):
    Jn=np.zeros((S.m,S.n))
    for kk in range(S.n):
        e_=np.zeros(S.n); e_[kk]=h; Jn[:,kk]=(S.res(q+e_,F)-S.res(q-e_,F))/(2*h)
    return Jn
J3=S3.jac(q20,F); print('row |J - J_FD| max %.2e'%np.abs(J3[-1]-fdjac(S3,q20)[-1]).max())
nu=np.zeros(S3.m); nu[-1]=1; qd=np.linalg.solve(J3,nu); hh=1e-4
gfd=-((S3.jac(q20+hh*qd,F)-S3.jac(q20-hh*qd,F))/(2*hh))@qd
print('gamma(driver) %.6e   FD %.6e'%(S3.gam(q20,qd,F)[-1],gfd[-1]))
print('d z_WC / d z_contact at +20 mm = %.6f'%qd[3*names.index('WC')+2])

print('\n=== 4. closed-form oracle (Dixon) vs Newton, driven by z_LBJ')
def points3s(P1,P2,P3,R1,R2,R3):
    u2=P2-P1; u3=P3-P1; c1=R1*R1; c4=0.5*(c1-(R2*R2-u2@u2)); c5=0.5*(c1-(R3*R3-u3@u3))
    n=np.cross(u2,u3); G=np.array([[u2@u2,u2@u3],[u3@u2,u3@u3]]); ab=np.linalg.solve(G,[c4,c5]); x0=ab[0]*u2+ab[1]*u3
    a=n@n; b=2*x0@n; c=x0@x0-c1; disc=b*b-4*a*c
    if disc<0: return []
    qq=-0.5*(b+np.copysign(np.sqrt(disc),b)); return [P1+x0+t*n for t in (qq/a,c/qq)]
def points2shp(P1,P2,R1,R2,zp):
    # two spheres and plane z=zp: radical line in the plane, intersect with circle of sphere 1
    w=zp-P1[2]; c1=R1*R1-w*w; u2,v2,w2=P2-P1; c2=R2*R2-(u2*u2+v2*v2+w2*w2)-w*w+2*w2*w
    # 2u2 u + 2 v2 v = c1-c2 ; u^2+v^2=c1   (choose larger divisor)
    k=0.5*(c1-c2)
    if abs(v2)>=abs(u2): A_,B_=-u2/v2,k/v2; a=1+A_*A_; b=2*A_*B_; c=B_*B_-c1; s=np.sqrt(b*b-4*a*c); us=[(-b+s)/(2*a),(-b-s)/(2*a)]; pts=[(u,A_*u+B_) for u in us]
    else: A_,B_=-v2/u2,k/u2; a=1+A_*A_; b=2*A_*B_; c=B_*B_-c1; s=np.sqrt(b*b-4*a*c); vs=[(-b+s)/(2*a),(-b-s)/(2*a)]; pts=[(A_*v+B_,v) for v in vs]
    return [P1+np.array([u,v,w]) for u,v in pts]
L=lambda a,b: np.linalg.norm(P0[a]-b if not isinstance(b,str) else P0[a]-P0[b])
drvL=DriverZ('LBJ',P0['LBJ'][2]); SL=System(names,cons+[drvL]); qL=q0.copy()
Aup,eup,_,_=axis_ps('UBJ',F['UF'],F['UR']); Aro,ero,_,_=axis_ps('PI',F['RA1'],F['RA2'])
worst=0
for dz in np.arange(-40,31,10.0):
    zp=P0['LBJ'][2]+dz; O={}
    O['LBJ']=max(points2shp(F['LF'],F['LR'],L('LBJ',F['LF']),L('LBJ',F['LR']),zp),key=lambda p:p[1])   # outboard root
    O['UBJ']=max(points3s(F['UF'],F['UR'],O['LBJ'],L('UBJ',F['UF']),L('UBJ',F['UR']),L('UBJ','LBJ')),key=lambda p:p[2])  # Dixon: larger z
    TI=F['TI0']; O['TRO']=max(points3s(O['LBJ'],O['UBJ'],TI,L('TRO','LBJ'),L('TRO','UBJ'),L('TRO',TI)),key=lambda p:p[0])  # front arm: larger x
    a=O['UBJ']-O['LBJ']; b=O['TRO']-O['LBJ']; X=np.column_stack([a,b,np.cross(a,b)])
    for p in ['WC','CP','SP']:
        al,_=RigidB.coeffs(P0,p,'LBJ','UBJ','TRO'); O[p]=O['LBJ']+X@al
    eL=F['LR']-F['LF']; al,_=LinComb.coeffs(P0,'PO',F['LF'],'LBJ',eL); b=O['LBJ']-F['LF']; O['PO']=F['LF']+np.column_stack([eL,b,np.cross(eL,b)])@al
    O['PI']=max(points3s(F['RA1'],F['RA2'],O['PO'],L('PI',F['RA1']),L('PI',F['RA2']),L('PI','PO')),key=lambda p:p[2])
    al,_=LinComb.coeffs({**P0},'RD',Aro,'PI',ero); b=O['PI']-Aro; O['RD']=Aro+np.column_stack([ero,b,np.cross(ero,b)])@al
    drvL.z=zp; qL,k,st=newton(SL,qL,F); Pn=SL.unpack(qL)
    err=max(np.abs(Pn[n]-O[n]).max() for n in names); worst=max(worst,err)
print('max |Newton - closed form| over z_LBJ = -40..+30 mm: %.2e mm'%worst)

print('\n=== 5. redundant constraint (LBJ distance to mid-point of the lower axis)')
M=0.5*(F['LF']+F['LR']); Fm={**F,'M':M}
red=Dist('M','LBJ',np.linalg.norm(P0['LBJ']-M)); S5=System(names,cons+[red,drv])
J5=S5.scale()[:,None]*S5.jac(q0,Fm); sv=np.linalg.svd(J5,compute_uv=False)
print('m = %d rows, n = %d, rank = %d, smallest singular values %s'%(S5.m,S5.n,np.linalg.matrix_rank(J5),np.array2string(sv[-3:],precision=3)))
Qr,Rr,piv=sla.qr(J5.T,pivoting=True); print('pivoted QR of J^T leaves row %d out of the pivot set (row 26 = added distance)'%piv[-1])
U,s_,Vt=np.linalg.svd(J5); w=U[:,-1]; big=np.argsort(-np.abs(w))[:4]; print('left null vector: largest entries on rows',big,np.round(w[big],4),' |J^T w| = %.1e'%np.linalg.norm(J5.T@w))
drv.z=P0['WC'][2]+25; lg=[]; q5,k,st=newton(S5,q0,Fm,lsq=True,log=lg)
print('least-squares Newton: status',st,'its',k,' max|D Phi| per it',['%.1e'%x[1] for x in lg])

print('\n=== 6. scalar and textbook cases')
class Scalar:
    def __init__(s,f,fq): s.f,s.fq=f,fq; s.m=1; s.n=1
    def res(s,q,F=None): return np.atleast_1d(s.f(q))
    def jac(s,q,F=None): return np.atleast_2d(s.fq(q))
    def scale(s): return np.ones(s.m)
l=np.sqrt(2)/2
for t0,qs,lab in [(0,2.0,'Haug 4.3.1 regular'),(np.pi/4,1.0,'Haug 4.3.1 singular root'),(3*np.pi/8,1.0,'Haug 4.3.1 no solution')]:
    S=Scalar(lambda q:(q[0]-np.cos(t0))**2+np.sin(t0)**2-l*l, lambda q:2*(q[0]-np.cos(t0)))
    lg=[]; q,k,st=newton(S,np.array([qs]),None,log=lg)
    rats=[lg[i][2]/lg[i-1][2] for i in range(1,min(len(lg),8))]
    print('%-28s status %-17s its %2d  q %.9f  step ratios %s'%(lab,st,k,q[0],np.round(rats,3)))
class Vec:
    def __init__(s,f,J): s.f,s.J=f,J; s.m=2; s.n=2
    def res(s,q,F=None): return s.f(q)
    def jac(s,q,F=None): return s.J(q)
    def scale(s): return np.ones(2)
T1=Vec(lambda x:np.array([(x[0]+3)*(x[1]**3-7)+18,np.sin(x[1]*np.exp(x[0])-1)]),
       lambda x:np.array([[x[1]**3-7,3*(x[0]+3)*x[1]**2],[x[1]*np.exp(x[0])*np.cos(x[1]*np.exp(x[0])-1),np.exp(x[0])*np.cos(x[1]*np.exp(x[0])-1)]]))
lg=[]; q,k,st=newton(T1,np.array([-0.5,1.4]),None,log=lg); print('Nocedal (11.30): status',st,'its',k,'errors',['%.1e'%x[2] for x in lg])
PW=Vec(lambda x:np.array([x[0],10*x[0]/(x[0]+0.1)+2*x[1]**2]),lambda x:np.array([[1,0],[(x[0]+0.1)**-2,4*x[1]]]))
lg=[]; q,k,st=newton(PW,np.array([3.0,1.0]),None,log=lg); print('Powell (11.41) from (3,1): status',st,'its',k,'x =',q,' LM steps used:',sum(1 for x in lg if len(x)==4)); print('   first iterates |r|:',['%.2e'%x[1] for x in lg[:8]],' step ratios late:',np.round([lg[i][2]/lg[i-1][2] for i in range(15,20)],3))

print('\n=== 7. rigid-body basis condition numbers, raw and column-normalised')
def cn(X): return np.linalg.cond(X), np.linalg.cond(X/np.linalg.norm(X,axis=0))
a=P0['UBJ']-P0['LBJ']; b=P0['TRO']-P0['LBJ']; print('upright [a b axb]: raw %.1f  normalised %.2f'%cn(np.column_stack([a,b,np.cross(a,b)])))
b=P0['LBJ']-F['LF']; print('lower arm [e b exb]: raw %.1f  normalised %.2f'%cn(np.column_stack([eL,b,np.cross(eL,b)])))
b=P0['PI']-Aro; print('rocker [e b exb]: raw %.1f  normalised %.2f'%cn(np.column_stack([ero,b,np.cross(ero,b)])))
