# shift.py <run bag> <out>: copy of the run bag's replayed topics, detections and thin points received 50 ms later
import sys, rosbag2_py as r
R=r.SequentialReader(); R.open(r.StorageOptions(uri=sys.argv[1],storage_id=''),r.ConverterOptions('','')); T=['/sins/dbscan_detector/fused/detections3d','/sins/dbscan_detector/fused/points_thin']
K=T+['/tf','/tf_static','/odometry/filtered','/yolo_seg_track/front_camera/detections','/yolo_seg_track/stereo_camera/detections']
W=r.SequentialWriter(); W.open(r.StorageOptions(uri=sys.argv[2],storage_id='mcap'),r.ConverterOptions('',''))
for t in R.get_all_topics_and_types():
    if t.name in K: W.create_topic(t)
R.set_filter(r.StorageFilter(topics=K)); n=0
while R.has_next():
    a,b,c=R.read_next(); W.write(a,b,c+(50_000_000 if a in T else 0)); n+=1
print('messages',n)
