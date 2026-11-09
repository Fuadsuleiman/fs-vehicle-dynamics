import numpy as np
P_={'A':(103,350,142),'B':(-127,350,128),'C':(-12,491,104),'D':(-12,589,127),'E':(122,345,-80),
'F':(-108,345,-80),'G':(7,620,-89),'H':(-156,545,178),'I':(-15,500,540),'J':(-156,317,186),
'P':(0,678,-265),'K':(0,600,0),'L':(0,678,0)}
p={k:np.array(v,float) for k,v in P_.items()}
def sk(r): return np.array([[0,-r[2],r[1]],[r[2],0,-r[0]],[-r[1],r[0],0]])
# unknown order: FA(0:3) FB(3:6) FD34(6:9) FE(9:12) FF(12:15) FG24(15:18) fS1 18 fS2 19
M=np.zeros((20,20)); b=np.zeros(20); I3=np.eye(3)
FP=np.array([0,0,10000.])
# body2: FE+FF+FG24=0 ; moments about G: (E-G)xFE+(F-G)xFF=0
M[0:3,9:12]=I3; M[0:3,12:15]=I3; M[0:3,15:18]=I3
M[3:6,9:12]=sk(p['E']-p['G']); M[3:6,12:15]=sk(p['F']-p['G'])
# body3: FA+FB+fS2*(C-I)+FD34=0; moments about D
rCI=p['C']-p['I']
M[6:9,0:3]=I3; M[6:9,3:6]=I3; M[6:9,19]=rCI; M[6:9,6:9]=I3
M[9:12,0:3]=sk(p['A']-p['D']); M[9:12,3:6]=sk(p['B']-p['D']); M[9:12,19]=np.cross(p['C']-p['D'],rCI)
# body4: -FD34 -FG24 + fS1*(H-J) + FP =0 ; moments about G
rHJ=p['H']-p['J']
M[12:15,6:9]=-I3; M[12:15,15:18]=-I3; M[12:15,18]=rHJ; b[12:15]=-FP
M[15:18,6:9]=-sk(p['D']-p['G']); M[15:18,18]=np.cross(p['H']-p['G'],rHJ); b[15:18]=-np.cross(p['P']-p['G'],FP)
M[18,12:15]=p['E']-p['F']; M[19,3:6]=p['A']-p['B']
x=np.linalg.solve(M,b); np.set_printoptions(suppress=True,precision=3)
for n,s in [('FA31',0),('FB31',3),('FD34',6),('FE21',9),('FF21',12),('FG24',15)]: print(n,x[s:s+3])
print('fS1',x[18],'fS2',x[19],'FC37',x[19]*rCI,'FH45',x[18]*rHJ)
# ---- geometry: shorten C-I by 100 by full Newton on point coords
mov=['C','D','G','H','P','K','L']
L0=np.linalg.norm(rCI)
cons=[('A','C'),('B','C'),('A','D'),('B','D'),('C','D'),('E','G'),('F','G'),('D','G'),('H','J'),('D','H'),('G','H'),
('P','D'),('P','G'),('P','H'),('K','D'),('K','G'),('K','H'),('L','D'),('L','G'),('L','H')]
d0={c:np.linalg.norm(p[c[0]]-p[c[1]]) for c in cons}
q={k:p[k].copy() for k in p}
idx={k:i for i,k in enumerate(mov)}
def solve(target):
  for it in range(50):
    res=[];Jr=[]
    allc=cons+[('C','I')]
    for c in allc:
      d=q[c[0]]-q[c[1]]; L=target if c==('C','I') else d0[c]
      res.append(d@d-L*L); row=np.zeros(3*len(mov))
      if c[0] in idx: row[3*idx[c[0]]:3*idx[c[0]]+3]+=2*d
      if c[1] in idx: row[3*idx[c[1]]:3*idx[c[1]]+3]-=2*d
      Jr.append(row)
    res=np.array(res);Jr=np.array(Jr)
    dx=np.linalg.lstsq(Jr,-res,rcond=None)[0]
    for k in mov: q[k]+=dx[3*idx[k]:3*idx[k]+3]
    if np.abs(dx).max()<1e-12: return it
n=0
for t in np.linspace(L0,L0-100,21)[1:]: n=solve(t)
np.set_printoptions(precision=4,suppress=True)
for k in mov: print(k,q[k])
def ang(u,v): return np.degrees(np.arccos(u@v/np.linalg.norm(u)/np.linalg.norm(v)))
KL=p['L']-p['K']; KL2=q['L']-q['K']
a=KL.copy();a[2]=0;c2=KL2.copy();c2[2]=0;print('steer',ang(a,c2), 'signed',np.degrees(np.arctan2(np.cross(a,c2)[2],a@c2)))
a=KL.copy();a[0]=0;c2=KL2.copy();c2[0]=0;print('camber',ang(a,c2),'signed about +x',np.degrees(np.arctan2(np.cross(a,c2)[0],a@c2)))
print('L0',L0)
