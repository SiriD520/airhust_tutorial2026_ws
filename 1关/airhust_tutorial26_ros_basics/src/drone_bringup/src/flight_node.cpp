// 标了 TODO 的地方需要你补全/修改
#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <std_msgs/Float32.h>

namespace {
constexpr double kTakeoffAltitude = 1.5;
constexpr double kStopDistance = 0.5;
}

double obstacle_distance = 2.0;

void obstacle_cb(const std_msgs::Float32::ConstPtr& msg) {
  obstacle_distance = msg->data;
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "flight_node");
  ros::NodeHandle nh;

  // The backend requires a setpoint at least once every 500 ms.
  // 20 Hz leaves enough margin for scheduling delays.
  ros::Rate rate(20.0);

  ros::Publisher g_setpoint_pub = nh.advertise<geometry_msgs::PoseStamped>("/drone/setpoint", 10);

  ros::Subscriber obstacle_sub = nh.subscribe(
      "/drone/sensor/obstacle_distance", 10, obstacle_cb);

  geometry_msgs::PoseStamped setpoint;
  setpoint.header.frame_id = "map";
  setpoint.pose.position.x = 0.0;
  setpoint.pose.position.y = 0.0;
  setpoint.pose.position.z = kTakeoffAltitude;
  setpoint.pose.orientation.x = 0.0;
  setpoint.pose.orientation.y = 0.0;
  setpoint.pose.orientation.z = 0.0;
  setpoint.pose.orientation.w = 1.0;

  ROS_INFO("flight_node ready");
  while (ros::ok()) {
    if (obstacle_distance < kStopDistance) {
      setpoint.pose.position.z = 0.0;
    }

    setpoint.header.stamp = ros::Time::now();
    g_setpoint_pub.publish(setpoint);
    ros::spinOnce();
    rate.sleep();
  }

  ROS_INFO("flight_node stopped");
  return 0;
}
