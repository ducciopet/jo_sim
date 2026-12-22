import rosbag2_py,pickle
from pathlib import Path
D='/home/duccio/datasets_SINS/derived/coda_windows/'; out={}
for c in ('0_w1','0_w2','0_w3','10_w1','10_w2','10_w3','10_w4','10_w5','16_w1'):
    for b in (f'coda{c}',f'coda{c}_stereo'+('_tc' if c.startswith('10_') else '')):
        r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=D+b,storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
        r.set_filter(rosbag2_py.StorageFilter(topics=['/tf_static'])); l=[]
        while r.has_next(): l.append(bytes(r.read_next()[1]))
        out[D+b]=l; print(b,len(l))
pickle.dump(out,open('/scr/static.pkl','wb'))
