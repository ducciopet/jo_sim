import glob,os,re
for p in sorted(glob.glob(os.path.dirname(os.path.abspath(__file__))+'/r*.pub'),key=lambda x:int(re.search(r'/r(\d+)_',x)[1])):
    b=p[:-4]; P=[l.split() for l in open(p)]; R={l.split()[0] for l in open(b+'.sub')}; q=lambda f:[int(x) for x in open(f).read().split('\n')[1].split()[1:]]
    a,c=q(b+'.snmp0'),q(b+'.snmp1'); m=sum(int(x[1]) for x in P)/max(1,len(P))/1e6; rb=[]; L=sum(x[0] not in R for x in P)
    print(os.path.basename(b),f'published {len(P)} ({m:.1f} MB) lost {L} = {100*L/max(1,len(P)):.1f}%  kernel RcvbufErrors {c[4]-a[4]}  socket rb {sorted(set(rb))}')
