23/12/2026, LOQ. Scoring only. Replaces rescore_23dec_views (327fe570): same content, plus the coda12_w1 correction in the main tables.
Source: rescore_23dec/joint (e4). Scripts: rescore_views.py, tables_views.py (tables_views.txt/.json, ablation_views.json), event_views.py.
Whether the paper uses the coda12_w1 correction, and which view is the primary one, is the user's decision.
Corrections, identical for every method:
 - coda2_w3: only the 185 stamps not already in coda2_w2 (also removes its 13.6 s without annotations, 137 grid frames);
 - coda12_w1: its 10.1 s without annotations (100 grid frames) are not scored;
 - coda0_w2: the 'Horse' statue is an ignored region.
Views: e3, pdprev, all360, each on all and official testing frames; state360 = state + --pd-everywhere; *_all = precision with the unmatched
predictions of that state. State sensitivities, raw conversion, e3ib, DFM recall by FOV and still-row split are in tables_views.txt too.
events/: velocity, per class, persistence and identity (SINS, arm P, trackers), loss causes, pd_on_moving. These use annotated stamps or
matched GT rows only, so stretches without annotations cannot change them; they change only through the 65 repeated stamps and the statue
(unseen: the stamps only; exposed 11/12: nothing). DFM in/out: 'in' + 'out' is less than 'all' because the GT is split per row, and the
rows at the cuts have no defined motion state.
JRDB and ForeLab have no such gaps: unchanged.
