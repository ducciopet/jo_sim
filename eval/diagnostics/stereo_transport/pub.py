import sys; sys.path.insert(0,'/home/ros/bags/replay'); import rclpy, realsense_bag_adapter as A
rclpy.init(); n=A.RealsenseBagAdapter(); f=open(sys.argv[1],'w',buffering=1); p=n.cloud_pubs['stereo_camera']; o=p.publish
class W:
    def publish(s,m): f.write(f'{m.header.stamp.sec}.{m.header.stamp.nanosec:09d} {len(m.data)}\n'); o(m)
n.cloud_pubs['stereo_camera']=W()
try: rclpy.spin(n)
except BaseException: pass
