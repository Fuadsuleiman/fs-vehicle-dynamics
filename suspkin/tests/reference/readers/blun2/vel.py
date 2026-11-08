import numpy as np
P_={'A':(103,350,142),'B':(-127,350,128),'C':(-12,491,104),'D':(-12,589,127),'E':(122,345,-80),
'F':(-108,345,-80),'G':(7,620,-89),'H':(-156,545,178),'I':(-15,500,540),'J':(-156,317,186),
'P':(0,678,-265),'K':(0,600,0),'L':(0,678,0)}
p={k:np.array(v,float) for k,v in P_.items()}
def sk(r): return np.array([[0,-r[2],r[1]],[r[2],0,-r[0]],[-r[1],r[0],0]])
# unknowns x=[f2,f3,w4(3),w5(3),VPx,VPy]; w x r = -sk(r) w
u2=p['E']-p['F']; u3=p['A']-p['B']; VPz=3366.0
def rows():
    A=np.zeros((10,10)); b=np.zeros(10)
    # VD = f3*u3 x (D-A); VG = f2*u2 x (G-E)
    cD=np.cross(u3,p['D']-p['A']); cG=np.cross(u2,p['G']-p['E'])
    # 1) VD - VG - w4x(D-G)=0
    A[0:3,1]=cD; A[0:3,0]=-cG; A[0:3,2:5]=sk(p['D']-p['G'])
    # 2) VH = VD + w4x(H-D) = w5 x (H-J)
    A[3:6,1]=cD; A[3:6,2:5]=-sk(p['H']-p['D']); A[3:6,5:8]=sk(p['H']-p['J'])
    # 3) VP = VG + w4x(P-G)
    A[6:9,0]=cG; A[6:9,2:5]=-sk(p['P']-p['G']); A[6,8]=-1; A[7,9]=-1; b[8]=VPz
    A[9,5:8]=p['H']-p['J']
    return A,b
A,b=rows(); x=np.linalg.solve(A,b); np.set_printoptions(precision=5,suppress=False)
print('f2,f3',x[:2],'w4',x[2:5],'w5',x[5:8],'VP',x[8:])
w2=x[0]*u2; w3=x[1]*u3; w4=x[2:5]; w5=x[5:8]
print('w2',w2,'w3',w3)
VC=np.cross(w3,p['C']-p['A']); VD=np.cross(w3,p['D']-p['A']); VG=np.cross(w2,p['G']-p['E']); VH=VD+np.cross(w4,p['H']-p['D'])
print('VC',VC,'VD',VD,'VG',VG,'VH',VH)
# damper: VC7=VC; VC6 = w6 x (C-I); VC6C7 = fvs*(C-I)?  VC6 - VC7 = fvs*(C-I)
rCI=p['C']-p['I']
M=np.zeros((4,4)); r=np.zeros(4)
M[0:3,0:3]=-sk(rCI); M[0:3,3]=-rCI; r[0:3]=VC  # w6 x rCI - fvs rCI = VC
M[3,0:3]=rCI
y=np.linalg.solve(M,r); print('w6',y[:3],'fvs',y[3],'VC6C7',y[3]*rCI, np.linalg.norm(y[3]*rCI))
import os,tempfile; np.save(os.path.join(os.environ.get('SUSPKIN_TMP',tempfile.gettempdir()),'blun2_vel.npy'),np.concatenate([x,y]))  # suspkin copy: no absolute path
