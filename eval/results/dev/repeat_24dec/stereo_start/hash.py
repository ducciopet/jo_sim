import rclpy, hashlib, numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as q
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import MarkerArray
rclpy.init(); n=Node('h')
def c(m): print('P',m.header.stamp.sec*10**9+m.header.stamp.nanosec,m.width*m.height,hashlib.md5(bytes(m.data)).hexdigest()[:10],flush=True)
def w(m):
    z=[k for k in m.markers if k.ns in('wall_bbox','floor') and k.action==0]
    if z: s=z[0].header.stamp; print('W',s.sec*10**9+s.nanosec,len(z),hashlib.md5(str(sorted((k.ns,round(k.pose.position.x,3),round(k.pose.position.y,3),round(k.pose.position.z,3),round(k.scale.x,3)) for k in z)).encode()).hexdigest()[:10],flush=True)
n.create_subscription(PointCloud2,'/sins/lidar/processed',c,q); n.create_subscription(MarkerArray,'/sins/static_structures/wall_markers',w,10)
try: rclpy.spin(n)
except BaseException: pass
