"""s06 checks: Haug Ex 4.3.1 Newton behaviour, rank loss of angle/parallel/rigid-body forms,
Dixon tripod (Points3S) on Blundell 2.3.1 data, Euler-parameter extraction near 180 deg."""
import numpy as np
from nc_lib import sk
np.set_printoptions(precision=6,suppress=True)
print('--- Haug Ex 4.3.1: Phi=(q-cos t)^2+sin^2 t-l^2, l=sqrt(2)/2')
l=np.sqrt(2)/2
for t0,q,label in [(0,2.0,'regular'),(np.pi/4,1.0,'singular (lock-up)'),(3*np.pi/8,1.0,'beyond lock-up')]:
    qs=[]; Ps=[]
    for k in range(16):
        P=(q-np.cos(t0))**2+np.sin(t0)**2-l*l; qs.append(q); Ps.append(P)
        Pq=2*(q-np.cos(t0))
        if abs(Pq)<1e-300: break
        q=q-P/Pq
    print(label,' q:',np.round(qs[:6],6),' |Phi| min %.3g'%min(abs(np.array(Ps))))
    if label.startswith('singular'):
        e=np.abs(np.array(qs)-np.sqrt(2)/2); print('   error ratios',np.round(e[1:8]/e[:7],4))
print('--- angle constraints: d Phi/d theta for dot (cos) and cross (sin) forms')
for th in [0.0,1e-3,np.pi/4,np.pi/2-1e-3,np.pi/2]:
    print('theta=%6.4f  dot form %.3e   cross form %.3e'%(th,abs(-np.sin(th)),abs(np.cos(th))))
print('--- parallel constraint u x v = 0 at u=v=(0.05,0.1,0.99)/|.|: Jacobian rows w.r.t. v (= u~ )')
u=np.array([0.05,0.1,0.99]); u/=np.linalg.norm(u); Jv=sk(u)
print(np.round(Jv,4),' row norms',np.round(np.linalg.norm(Jv,axis=1),4),' drop row',int(np.argmax(np.abs(u))),'(largest component z)')
print('--- rigid triangle by 3 distances: rank of Jacobian (9 unknowns, 3 rows) as k approaches line ij')
for off in [100,10,1,0]:
    pi=np.array([0,0,0.]); pj=np.array([100,0,0.]); pk=np.array([50,off,0.])
    J=np.zeros((3,9))
    for r,(a,b) in enumerate([(0,1),(1,2),(2,0)]):
        P=[pi,pj,pk]; d=P[b]-P[a]; J[r,3*a:3*a+3]-=2*d; J[r,3*b:3*b+3]+=2*d
    s=np.linalg.svd(J,compute_uv=False); print('offset %5.1f  singular values'%off,np.round(s,4))
print('--- two-ball link as a 2-point body: free spin is not representable; as body with 6 dof + 2 spheres -> 1 extra null')
print('    (point coordinates: link = 1 distance equation; no spin coordinate exists)')
print('--- Dixon Points3S (two radical planes + sphere 1) on Blundell 2.3.1 data')
A=np.array([103,350,142.]); B=np.array([-127,350,128.]); C=np.array([-15,500,540.])
R=np.array([172.064,183.527,401.103])
def points3s(P1,P2,P3,R1,R2,R3):
    u2=P2-P1; u3=P3-P1; c1=R1*R1; c2=R2*R2-u2@u2; c3=R3*R3-u3@u3
    c4=0.5*(c1-c2); c5=0.5*(c1-c3)
    n=np.cross(u2,u3)
    # line of the two radical planes: x = x0 + t n, x0 in span(u2,u3)
    G=np.array([[u2@u2,u2@u3],[u3@u2,u3@u3]]); ab=np.linalg.solve(G,[c4,c5]); x0=ab[0]*u2+ab[1]*u3
    a=n@n; b=2*x0@n; c=x0@x0-c1; disc=b*b-4*a*c
    if disc<0: return []
    sq=np.sqrt(disc); qq=-0.5*(b+np.copysign(sq,b))           # inverted quadratic formula, no cancellation
    ts=[qq/a, c/qq] if qq!=0 else [0.0]
    return [P1+x0+t*n for t in ts]
for D in points3s(A,B,C,*R): print('  D =',np.round(D,3),' residuals',np.round([np.linalg.norm(D-A)-R[0],np.linalg.norm(D-B)-R[1],np.linalg.norm(D-C)-R[2]],6))
print('--- Euler parameters from A near 180 deg: naive e0-pivot vs largest-component pivot (Shepperd-type)')
def A_of(p):
    e0=p[0]; e=p[1:]; return (2*e0*e0-1)*np.eye(3)+2*(np.outer(e,e)+e0*sk(e))
def naive(A):
    e0=np.sqrt(max((np.trace(A)+1)/4,0)); return np.array([e0,(A[2,1]-A[1,2])/(4*e0),(A[0,2]-A[2,0])/(4*e0),(A[1,0]-A[0,1])/(4*e0)])
def pivot(A):
    t=np.trace(A); d=np.array([(t+1)/4,(1+2*A[0,0]-t)/4,(1+2*A[1,1]-t)/4,(1+2*A[2,2]-t)/4]); k=int(np.argmax(d)); p=np.zeros(4); p[k]=np.sqrt(d[k])
    S=[(A[2,1]-A[1,2]),(A[0,2]-A[2,0]),(A[1,0]-A[0,1])]   # 4 e0 ei
    Q={(1,2):A[0,1]+A[1,0],(1,3):A[0,2]+A[2,0],(2,3):A[1,2]+A[2,1]}  # 4 ei ej
    for j in range(4):
        if j==k: continue
        if k==0: p[j]=S[j-1]/(4*p[0])
        elif j==0: p[0]=S[k-1]/(4*p[k])
        else: p[j]=Q[tuple(sorted((k,j)))]/(4*p[k])
    return p*np.sign(p[0]) if p[0]!=0 else p
ax=np.array([1,2,2.])/3
for ang in [np.pi-1e-4,np.pi-1e-7,np.pi-1e-9]:
    p=np.r_[np.cos(ang/2),ax*np.sin(ang/2)]; A=A_of(p)
    pn=naive(A); pp=pivot(A)
    print('angle pi-%.0e: |A(p_naive)-A| %.1e   |A(p_pivot)-A| %.1e'%(np.pi-ang,np.abs(A_of(pn)-A).max(),np.abs(A_of(pp)-A).max()))
