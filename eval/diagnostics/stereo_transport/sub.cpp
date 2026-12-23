#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <cstdio>
int main(int c,char**v){rclcpp::init(c,v);auto n=rclcpp::Node::make_shared("probe_sub");FILE*f=fopen(v[1],"w");
auto s=n->create_subscription<sensor_msgs::msg::PointCloud2>("/stereo_camera/camera/depth/color/points",rclcpp::SensorDataQoS(),[f](sensor_msgs::msg::PointCloud2::ConstSharedPtr m){fprintf(f,"%d.%09u %zu\n",m->header.stamp.sec,m->header.stamp.nanosec,m->data.size());fflush(f);});
rclcpp::spin(n);rclcpp::shutdown();}
