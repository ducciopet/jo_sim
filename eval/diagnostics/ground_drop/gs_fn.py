src=open('eval/scripts/analysis/fn_kinds.py').read().split("if __name__")[0].replace("J = Path(__file__).resolve().parents[3]","J=Path.cwd()").replace("w, k = job;","w, k, arm = job;").replace('''eval/results/dev/pairsplit2_aw/e4/PS2/e3/PS2{'' if''','''eval/results/dev/groundstep_aw/coda_e4/{arm}/e3/{arm}{'' if''').replace("out.append((w,","out.append((arm, w,")
exec(src)
with Pool(12) as p: D=pd.DataFrame([r for x in p.imap_unordered(one,[(w,k,a) for w in ('16_w1','10_w2') for k in range(1,6) for a in('PS2','GS')]) for r in x],columns='arm w k t id state in_fov cls npts since own'.split())
D.to_csv('/scr/gsfn.csv.gz',index=False); pd.set_option('display.width',200)
D['c']=D.cls.where(D.cls.isin(['Pedestrian','Bike','Scooter']),'vehicle/other')
for w in('16_w1','10_w2'):
    q=D[D.w==w]; print('##',w); print(q.groupby(['state','in_fov','c','arm']).size().unstack(fill_value=0).div(5).assign(d=lambda x:x.GS-x.PS2)[['PS2','GS','d']].round(1).to_string())
    print(q.groupby(['state','c','arm','k']).size().unstack(fill_value=0).to_string())
    a=q.groupby(['id','cls','state','arm']).size().unstack(fill_value=0).div(5).assign(d=lambda x:x.GS-x.PS2).sort_values('d'); print(pd.concat([a.head(7),a.tail(9)]).round(1).to_string())
