import json,glob,os
for view in ['e3','e3/test','pdprev','state']:
  print('==',view)
  tot={}
  for w in range(1,6):
    row=[]
    for arm,tag in [('P','S10P'),('T','S10T')]:
      for r in ['','r2','r3']:
        f=f'{arm}/{view}/{tag}{r}_10_w{w}.json'
        if not os.path.exists(f): continue
        m=json.load(open(f))['metrics']['full']
        row.append(f"{arm}{r or 'r1'} {m['mota']*100 if abs(m['mota'])<=1.5 else m['mota']:.1f}")
        t=tot.setdefault((arm,r),[0,0,0,0]); t[0]+=m['fp'];t[1]+=m['fn'];t[2]+=m['idsw'];t[3]+=m['num_gt']
    print(f'10_w{w}',' | '.join(row))
  for k,t in tot.items(): print(k, 'pooled MOTA %.1f FP %d FN %d IDSW %d'%(100*(1-(t[0]+t[1]+t[2])/t[3]),*t[:3]))
