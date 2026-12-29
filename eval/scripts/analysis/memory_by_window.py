# Boxes on a class in memory by window and place, both arms of classrec36 (from the looks_* files); from the repository root: memory_by_window.py
import pandas as pd; O='eval/results/dev/classrec36_aw'
for s in ('dev','unseen'):
    A=pd.concat([pd.read_csv(f'{O}/looks_{s}_{a}.csv.gz').assign(arm=a) for a in ('BA','CR')]); A=A[A.mem.astype(bool)]
    print(s); print(A.pivot_table(index='w',columns=['truth','arm'],values='tid',aggfunc='size',fill_value=0).to_string())
    B=A[A.truth!='other']; B=B.assign(p=(B.x/2).round().astype(int).astype(str)+','+(B.y/2).round().astype(int).astype(str)); T=B.pivot_table(index=['w','cls','truth','p'],columns='arm',values='tid',aggfunc='size',fill_value=0).reindex(columns=['BA','CR'],fill_value=0); print(T[(T.BA-T.CR).abs()>8].to_string())
