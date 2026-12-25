import sys,re
def load(f):
    S,C={},{}
    for l in open(f):
        p=l.split()
        if p[0]=='S':
            d=dict(x.split('=',1) for x in p[2:] if '=' in x); d['cam']=' '.join(x for x in p[2:] if '=' not in x); S[p[1]]=d
        else: C[p[1]]=dict(x.split('=',1) for x in p[2:])
    return S,C
def cmp(a,b):
    (A,CA),(B,CB)=load(a),load(b); T=sorted(set(A)&set(B)); print(f'{a.split("/")[-1]} vs {b.split("/")[-1]}: scans {len(A)} {len(B)} common {len(T)}')
    for k in ['cam','grid','floor','walls','above','out']:
        e=[A[t][k]==B[t][k] for t in T]; f=e.index(False) if False in e else -1
        print(f'   {k:6} same {100*sum(e)/len(e):5.1f}%  first diff at scan {f}', (A[T[f]][k],B[T[f]][k]) if f>=0 else '')
    n=[abs(int(A[t]['out'].split(':')[0])-int(B[t]['out'].split(':')[0]))/int(A[t]['out'].split(':')[0]) for t in T]; print('   out points differ mean %.2f%% max %.1f%%'%(100*sum(n)/len(n),100*max(n)))
    c=sorted(set(CA)&set(CB)); print('   camera frames',len(CA),len(CB),'common',len(c),'same input %.0f%%'%(100*sum(CA[t]['in']==CB[t]['in'] for t in c)/max(1,len(c))),'same pose %.0f%%'%(100*sum(CA[t]['T']==CB[t]['T'] for t in c)/max(1,len(c))))
    off=[A[t]['cam'].split(':')[1] if ':' in A[t]['cam'] else 'none' for t in T]; ofb=[B[t]['cam'].split(':')[1] if ':' in B[t]['cam'] else 'none' for t in T]; print('   scans using another camera frame: %d'%sum(x!=y for x,y in zip(off,ofb)))
if __name__=='__main__':
    for i in range(1,len(sys.argv),2): cmp(sys.argv[i],sys.argv[i+1])
