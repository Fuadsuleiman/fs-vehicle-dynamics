import numpy as np
import os; exec(open(os.path.join(os.path.dirname(os.path.abspath(__file__)),'vel.py'), encoding="utf-8").read().split("np.save")[0].replace("print(","(lambda *a,**k:None)("))
w6=y[:3]; fvs=y[3]
# accel: A_X = alpha x r + w x (w x r). Unknowns g2,g3,al4,al5,APx,APy
def cen(w,r): return np.cross(w,np.cross(w,r))
A=np.zeros((10,10)); b=np.zeros(10)
rDA=p['D']-p['A']; rGE=p['G']-p['E']
cD=np.cross(u3,rDA); cG=np.cross(u2,rGE)
cenD=cen(w3,rDA); cenG=cen(w2,rGE)
# AD = AG + al4x(D-G)+cen(w4,D-G)
A[0:3,1]=cD; A[0:3,0]=-cG; A[0:3,2:5]=sk(p['D']-p['G']); b[0:3]=-cenD+cenG+cen(w4,p['D']-p['G'])
# AD + al4x(H-D)+cen(w4,H-D) = al5x(H-J)+cen(w5,H-J)
A[3:6,1]=cD; A[3:6,2:5]=-sk(p['H']-p['D']); A[3:6,5:8]=sk(p['H']-p['J']); b[3:6]=-cenD-cen(w4,p['H']-p['D'])+cen(w5,p['H']-p['J'])
# AP = AG + al4x(P-G)+cen
A[6:9,0]=cG; A[6:9,2:5]=-sk(p['P']-p['G']); A[6,8]=-1; A[7,9]=-1; b[6:9]=-cenG-cen(w4,p['P']-p['G']); b[8]+=0.0
A[9,5:8]=p['H']-p['J']
x2=np.linalg.solve(A,b)
g2,g3=x2[:2]; al2=g2*u2; al3=g3*u3; al4=x2[2:5]; al5=x2[5:8]
print('g2,g3',g2,g3);print('al2',al2,'al3',al3,'al4',al4,'al5',al5,'AP',x2[8:])
AC=np.cross(al3,p['C']-p['A'])+cen(w3,p['C']-p['A']); AD=np.cross(al3,rDA)+cenD; AG=np.cross(al2,rGE)+cenG
AH=AD+np.cross(al4,p['H']-p['D'])+cen(w4,p['H']-p['D'])
print('AC',AC,'AD',AD,'AG',AG,'AH',AH)
# damper: AC6 = al6 x rCI + cen(w6,rCI); AC6C7 = AC6-AC7 = 2 w6 x Vs + As rCI   with Vs = VC6C7 = fvs*rCI (sign as solved: VC6 - VC7 = -fvs rCI?)
rCI=p['C']-p['I']; VC6=np.cross(w6,rCI); Vrel=VC6-VC
print('Vrel',Vrel)
M=np.zeros((4,4)); r=np.zeros(4)
# al6 x rCI + cen - AC = 2 w6 x Vrel + As rCI
M[0:3,0:3]=-sk(rCI); M[0:3,3]=-rCI; r[0:3]=AC-cen(w6,rCI)+2*np.cross(w6,Vrel); M[3,0:3]=rCI
z=np.linalg.solve(M,r); print('al6',z[:3],'As',z[3],'AC6C7',2*np.cross(w6,Vrel)+z[3]*rCI)
