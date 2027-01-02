"""s06 check: the illustrative corner of dw_pushrod.py has a rocker over-centre (pushrod in line with
rocker radius) near +41 mm wheel-centre bump. Natural continuation in z_WC fails there; the kinematic
Jacobian stays full rank (avoidable singularity of the driver), the augmented one goes singular.
Path following with the fastest-changing-coordinate corrector (Nocedal & Wright 1st ed. 11.3) passes it."""
exec(open('dw_pushrod.py', encoding="utf-8").read().split('# quadratic convergence')[0])
D=kin.scale()
def tangent(q,tprev=None):
    J=D[:,None]*kin.jac(q,F); u,s,vt=np.linalg.svd(J); t=vt[-1]
    if tprev is not None and t@tprev<0: t=-t
    if tprev is None and t[3*names.index('WC')+2]<0: t=-t      # start moving into bump
    return t
def corrector(qp,i,kmax=20):
    q=qp.copy()
    for k in range(kmax):
        r=np.concatenate([kin.res(q,F),[q[i]-qp[i]]])
        J=np.vstack([kin.jac(q,F),np.eye(kin.n)[i]])
        dq=np.linalg.solve(J,-r); q+=dq
        if np.abs(dq).max()<1e-10: return q,k+1,True
    return q,kmax,False
iz=3*names.index('WC')+2
q=q0.copy(); t=tangent(q); h=2.0; prev_det=None; zmax=-1e9
rows=[]
for step in range(200):
    i=int(np.argmax(np.abs(t)))
    qn,k,ok=corrector(q+h*t,i)
    if not ok: h/=2; continue
    tn=tangent(qn,t)
    Ja=np.vstack([kin.jac(qn,F),np.eye(kin.n)[iz]]); Ja=np.vstack([D[:,None]*kin.jac(qn,F),np.eye(kin.n)[iz]])
    d=np.sign(np.linalg.det(Ja)); dz=qn[iz]-P0['WC'][2]
    if prev_det is not None and d!=prev_det: rows.append(('*** sign(det[Phi_q; e_zWC]) changed between z=%.3f and z=%.3f (dz/ds: %+.4f -> %+.4f)'%(q[iz]-P0['WC'][2],dz,t[iz],tn[iz])))
    prev_det=d; zmax=max(zmax,dz)
    if step%10==0 or abs(tn[iz])<0.05: rows.append('step %2d  dz_WC %8.3f  held coord %2d  corrector its %d  dz/ds %+.4f'%(step,dz,i,k,tn[iz]))
    q,t=qn,tn
    if dz<0 and zmax>30: break
for r in rows: print(r)
print('max wheel-centre bump reached on the path: %.3f mm (travel limit, rocker over centre)'%zmax)
Pq={**F,**kin.unpack(q)}
print('max link length error at end of path (mm): %.2e'%max(abs(np.linalg.norm(Pq[c.j]-Pq[c.i])-c.L) for c in cons if isinstance(c,Dist)))
