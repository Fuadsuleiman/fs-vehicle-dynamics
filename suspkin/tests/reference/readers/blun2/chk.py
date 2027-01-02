import numpy as np
import os; src=open(os.path.join(os.path.dirname(os.path.abspath(__file__)),'static_geom.py'), encoding="utf-8").read()
src="mov="+src.split("n=0")[0].split("mov=",1)[1]
P_={'A':(103,350,142),'B':(-127,350,128),'C':(-12,491,104),'D':(-12,589,127),'E':(122,345,-80),
'F':(-108,345,-80),'G':(7,620,-89),'H':(-156,545,178),'I':(-15,500,540),'J':(-156,317,186),
'P':(0,678,-265),'K':(0,600,0),'L':(0,678,0)}
p={k:np.array(v,float) for k,v in P_.items()}; rCI=p['C']-p['I']
exec(src)
out=[]
for t in np.linspace(L0,L0-100,101)[1:]:
    solve(t); kl=q['L']-q['K']
    out.append((q['P'][2]+265, np.degrees(np.arctan2(kl[2],kl[1])), np.degrees(np.arctan2(-kl[0],kl[1])), q['P'][1]-678, q['P'][0]))
out=np.array(out)
for r in out[[0,4,9,24,49,74,99]]: print(np.round(r,4))
