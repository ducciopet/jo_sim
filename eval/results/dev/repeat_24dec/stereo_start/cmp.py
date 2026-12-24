import itertools, sys, difflib
for w in sys.argv[1:]:
    for v in('old','new'):
        A={}
        for d in '0.0 0.12 0.24 0.36'.split():
            p,m={},[]
            for l in open(f'o2/{w}_{v}_{d}.txt'):
                k,t,n,h=l.split()
                if k=='P': p[int(t)]=h
                else: m.append(h)
            A[d]=(p,m)
        print(w,v)
        for a,b in itertools.combinations(A,2):
            x,y=A[a][0],A[b][0]; T=sorted(set(x)&set(y)); e=[x[t]==y[t] for t in T]; n=len(e); q=[100*sum(e[i*n//5:(i+1)*n//5])/max(1,(i+1)*n//5-i*n//5) for i in range(5)]
            print('  ',a,b,'scans',n,'same LiDAR cloud %.0f%%'%(100*sum(e)/max(1,n)),'by fifth',' '.join('%.0f'%z for z in q))
