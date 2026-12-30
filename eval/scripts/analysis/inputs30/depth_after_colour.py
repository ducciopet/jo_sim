import numpy as np,rosbag2_py as rb
D='/home/duccio/datasets_SINS/derived/frontcal_root/derived/coda_windows/coda'
for w in '0_s1 0_s2 0_s3 10_s1 10_s2 10_s3 10_s4 10_s5'.split():
    R=rb.SequentialReader(); R.open(rb.StorageOptions(uri=D+w,storage_id='mcap'),rb.ConverterOptions('','')); R.set_filter(rb.StorageFilter(topics=['/front_camera/camera/depth/camera_info','/front_camera/camera/color/camera_info'])); T={'c':[],'d':[]}
    while R.has_next():
        k,x,t=R.read_next(); T['d' if 'depth' in k else 'c'].append(int.from_bytes(x[4:8],'little')+int.from_bytes(x[8:12],'little')*1e-9)
    c,d=np.array(T['c']),np.array(T['d']); i=np.searchsorted(c,d)-1; k=i>=0; g=(d[k]-c[i[k]])*1e3; print(w,'prof-colore precedente, istogramma da 10 ms',np.histogram(g,np.arange(0,151,10))[0],'colori usati piu volte',int((np.diff(i[k])==0).sum()),'colori saltati',int((np.diff(i[k])>1).sum()))
    if w in('10_s2','10_s4'): print('  colore',np.round(c[20:32]-c[20],3),'\n  prof  ',np.round(d[20:32]-c[20],3))
