import sys; sys.path.insert(0,'/tmp/claude-1000/s/993982150894/scratchpad/up'); from cmp import load
import glob
def n(x): return int(x.split(':')[0])
print('pair | clouds arrived | identical scans % | points differ: mean % | by fifth of the window | scans > 1% | walls identical %')
for p in sys.argv[1:]:
    a,b=p.split(','); (A,CA),(B,CB)=load(a+'.txt'),load(b+'.txt'); T=sorted(set(A)&set(B)); d=[100*abs(n(A[t]['out'])-n(B[t]['out']))/n(A[t]['out']) for t in T]; m=len(T)
    print(f"{p:34} {len(CA)}/{len(CB)} | {100*sum(A[t]['out']==B[t]['out'] for t in T)/m:5.1f} | {sum(d)/m:5.2f} | {' '.join('%.2f'%(sum(d[i*m//5:(i+1)*m//5])/(m//5)) for i in range(5))} | {100*sum(x>1 for x in d)/m:4.0f}% | {100*sum(A[t]['walls']==B[t]['walls'] for t in T)/m:5.1f}")
