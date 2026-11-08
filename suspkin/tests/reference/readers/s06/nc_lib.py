"""Minimal natural-coordinate constraint library used to check the Solver section (s06).
Points only (mm). Each constraint returns residual r (m,), Jacobian blocks {point: (m,3)},
and gamma(qdot) such that Phi_q qddot = gamma (scleronomic part; drivers add their own terms).
"""
import numpy as np
def sk(a):
    return np.array([[0,-a[2],a[1]],[a[2],0,-a[0]],[-a[1],a[0],0.]])

class Dist:                      # |rj - ri|^2 - L^2
    def __init__(s,i,j,L): s.i,s.j,s.L=i,j,L; s.m=1
    def res(s,P): d=P[s.j]-P[s.i]; return np.array([d@d-s.L**2])
    def jac(s,P): d=P[s.j]-P[s.i]; return {s.i:-2*d[None,:], s.j:2*d[None,:]}
    def gam(s,P,V): dv=V[s.j]-V[s.i]; return np.array([-2*dv@dv])
    def scale(s): return np.array([1/(2*s.L)])

class PlaneSphere:               # point P rotating about fixed axis (A,e): (P-A).e - h ; |P-A|^2 - R^2
    def __init__(s,p,A,e,h,R): s.p,s.A,s.e,s.h,s.R=p,np.asarray(A,float),np.asarray(e,float)/np.linalg.norm(e),h,R; s.m=2
    def res(s,P): d=P[s.p]-s.A; return np.array([d@s.e-s.h, d@d-s.R**2])
    def jac(s,P): d=P[s.p]-s.A; return {s.p:np.vstack([s.e,2*d])}
    def gam(s,P,V): v=V[s.p]; return np.array([0.,-2*v@v])
    def scale(s): return np.array([1.,1/(2*s.R)])

class LinComb:                   # Form L: rP - rO - a1*e - a2*(rM-rO) - a3*e x (rM-rO), e constant, O fixed
    def __init__(s,p,O,M,e,alpha): s.p,s.O,s.M,s.e,s.al=p,np.asarray(O,float),M,np.asarray(e,float),np.asarray(alpha,float); s.m=3
    def res(s,P):
        b=P[s.M]-s.O; a1,a2,a3=s.al
        return P[s.p]-s.O-a1*s.e-a2*b-a3*np.cross(s.e,b)
    def jac(s,P):
        a1,a2,a3=s.al; return {s.p:np.eye(3), s.M:-a2*np.eye(3)-a3*sk(s.e)}
    def gam(s,P,V): return np.zeros(3)
    def scale(s): return np.ones(3)
    @staticmethod
    def coeffs(P0,p,O,M,e):
        b=P0[M]-O; X=np.column_stack([e,b,np.cross(e,b)]); return np.linalg.solve(X,P0[p]-O), np.linalg.cond(X)

class RigidB:                    # Form B: rP - ri - a1*a - a2*b - a3*(a x b), a=rj-ri, b=rk-ri
    def __init__(s,p,i,j,k,alpha): s.p,s.i,s.j,s.k,s.al=p,i,j,k,np.asarray(alpha,float); s.m=3
    def res(s,P):
        a=P[s.j]-P[s.i]; b=P[s.k]-P[s.i]; a1,a2,a3=s.al
        return P[s.p]-P[s.i]-a1*a-a2*b-a3*np.cross(a,b)
    def jac(s,P):
        a=P[s.j]-P[s.i]; b=P[s.k]-P[s.i]; a1,a2,a3=s.al; I=np.eye(3)
        Jj=-a1*I+a3*sk(b); Jk=-a2*I-a3*sk(a)
        return {s.p:I, s.j:Jj, s.k:Jk, s.i:-I-Jj-Jk}
    def gam(s,P,V):
        av=V[s.j]-V[s.i]; bv=V[s.k]-V[s.i]; return 2*s.al[2]*np.cross(av,bv)
    def scale(s): return np.ones(3)
    @staticmethod
    def coeffs(P0,p,i,j,k):
        a=P0[j]-P0[i]; b=P0[k]-P0[i]; X=np.column_stack([a,b,np.cross(a,b)])
        return np.linalg.solve(X,P0[p]-P0[i]), np.linalg.cond(X)

class TieRod:                    # |r_TRO - (TI0 + s*e)|^2 - L^2 ; s = rack travel parameter
    def __init__(s,p,TI0,e,L): s.p,s.T0,s.e,s.L=p,np.asarray(TI0,float),np.asarray(e,float)/np.linalg.norm(e),L; s.m=1; s.srack=0.
    def res(s,P): d=P[s.p]-(s.T0+s.srack*s.e); return np.array([d@d-s.L**2])
    def jac(s,P): d=P[s.p]-(s.T0+s.srack*s.e); return {s.p:2*d[None,:]}
    def dds(s,P): d=P[s.p]-(s.T0+s.srack*s.e); return np.array([-2*d@s.e])
    def gam(s,P,V): v=V[s.p]; return np.array([-2*v@v])   # rack held (sdot=0)
    def scale(s): return np.array([1/(2*s.L)])

class DriverZ:                   # z_p - zstar
    def __init__(s,p,z): s.p,s.z=p,z; s.m=1
    def res(s,P): return np.array([P[s.p][2]-s.z])
    def jac(s,P): return {s.p:np.array([[0,0,1.]])}
    def gam(s,P,V): return np.zeros(1)
    def scale(s): return np.ones(1)

class System:
    def __init__(s,names,cons): s.names=names; s.cons=cons; s.idx={n:i for i,n in enumerate(names)}; s.n=3*len(names); s.m=sum(c.m for c in cons)
    def unpack(s,q): return {n:q[3*i:3*i+3] for n,i in s.idx.items()}
    def res(s,q,P0=None):
        P=dict(P0 or {}); P.update(s.unpack(q)); return np.concatenate([c.res(P) for c in s.cons])
    def jac(s,q,P0=None):
        P=dict(P0 or {}); P.update(s.unpack(q)); J=np.zeros((s.m,s.n)); r=0
        for c in s.cons:
            for k,B in c.jac(P).items():
                if k in s.idx: J[r:r+c.m,3*s.idx[k]:3*s.idx[k]+3]+=B
            r+=c.m
        return J
    def gam(s,q,qd,P0=None):
        P=dict(P0 or {}); P.update(s.unpack(q)); V={k:np.zeros(3) for k in P}; V.update(s.unpack(qd))
        return np.concatenate([c.gam(P,V) for c in s.cons])
    def scale(s): return np.concatenate([c.scale() for c in s.cons])
