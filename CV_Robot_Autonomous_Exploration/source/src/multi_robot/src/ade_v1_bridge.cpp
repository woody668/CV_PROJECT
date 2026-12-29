// Keep upstream string-valued model names and frame IDs local to one stack.
#include <cmath>
#include <ros/ros.h>
#include <gazebo_msgs/ModelState.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <tf2_ros/transform_broadcaster.h>

class Bridge {
 public:
  explicit Bridge(ros::NodeHandle nh) : nh_(nh), name_(nh.getNamespace().substr(1)) {
    model_ = nh_.advertise<gazebo_msgs::ModelState>("/gazebo/set_model_state", 32);
    odom_ = nh_.advertise<nav_msgs::Odometry>("state_estimation", 5);
    scan_odom_ = nh_.advertise<nav_msgs::Odometry>("state_estimation_at_scan", 5);
    scan_ = nh_.advertise<sensor_msgs::PointCloud2>("sensor_scan", 2);
    registered_ = nh_.advertise<sensor_msgs::PointCloud2>("registered_scan", 2);
    path_ = nh_.advertise<nav_msgs::Path>("path", 2);
    free_ = nh_.advertise<sensor_msgs::PointCloud2>("free_paths", 1);
    cmd_ = nh_.advertise<geometry_msgs::TwistStamped>("cmd_vel", 5);
    goal_ = nh_.advertise<geometry_msgs::PointStamped>("selected_waypoint", 1);
    model_in_ = nh_.subscribe("internal/model_state", 64, &Bridge::model, this);
    odom_in_ = nh_.subscribe("internal/odom", 5, &Bridge::odom, this);
    scan_odom_in_ = nh_.subscribe("internal/scan_odom", 5, &Bridge::scanOdom, this);
    registered_in_ = nh_.subscribe("internal/registered_scan", 2, &Bridge::registeredScan, this);
    scan_in_ = nh_.subscribe("internal/sensor_scan", 2, &Bridge::scan, this);
    path_in_ = nh_.subscribe("internal/path", 2, &Bridge::path, this);
    free_in_ = nh_.subscribe("internal/free_paths", 1, &Bridge::freePaths, this);
    cmd_in_ = nh_.subscribe("internal/cmd_vel", 5, &Bridge::command, this);
    goal_in_ = nh_.subscribe("goal", 1, &Bridge::goal, this);
    timer_ = nh_.createTimer(ros::Duration(0.2), &Bridge::repeatGoal, this);
  }
 private:
  void broadcast(const geometry_msgs::Pose& pose, const std_msgs::Header& header,
                 const std::string& child, ros::Time& last_stamp) {
    if (header.stamp <= last_stamp) return;
    last_stamp = header.stamp;
    geometry_msgs::TransformStamped t;
    t.header = header;
    t.child_frame_id = child;
    t.transform.translation.x = pose.position.x;
    t.transform.translation.y = pose.position.y;
    t.transform.translation.z = pose.position.z;
    t.transform.rotation = pose.orientation;
    tf_.sendTransform(t);
  }
  void model(gazebo_msgs::ModelState msg) {
    if (msg.model_name == "lidar") {
      // ADEV keeps the scanner yaw aligned to map while the body turns.
      // Its registration uses the model origin as the scan origin. Move the
      // housing down along its local Z so the VLP-16 ray origin matches it.
      std_msgs::Header h;
      h.frame_id = "map";
      h.stamp = ros::Time::now();
      broadcast(msg.pose, h, name_ + "/lidar", last_lidar_stamp_);
      const auto& q = msg.pose.orientation;
      const double dz = 0.0377;  // VLP-16.urdf.xacro: base_scan_joint
      msg.pose.position.x -= dz * 2 * (q.x*q.z + q.w*q.y);
      msg.pose.position.y -= dz * 2 * (q.y*q.z - q.w*q.x);
      msg.pose.position.z -= dz * (1 - 2 * (q.x*q.x + q.y*q.y));
    }
    msg.model_name = name_ + "_" + msg.model_name;
    model_.publish(msg);
  }
  void odom(nav_msgs::Odometry msg) {
    msg.child_frame_id = name_ + "/sensor";
    broadcast(msg.pose.pose, msg.header, msg.child_frame_id, last_odom_stamp_);
    odom_.publish(msg);
  }
  void scanOdom(nav_msgs::Odometry msg) {
    msg.child_frame_id = name_ + "/sensor_at_scan";
    broadcast(msg.pose.pose, msg.header, msg.child_frame_id, last_scan_stamp_);
    scan_odom_.publish(msg);
  }
  void registeredScan(sensor_msgs::PointCloud2 msg) {
    // vehicleSimulator has already registered these points into map coordinates.
    msg.header.frame_id = "map";
    registered_.publish(msg);
  }
  void scan(sensor_msgs::PointCloud2Ptr msg) {
    if (msg->header.frame_id != "sensor_at_scan") return;
    msg->header.frame_id = name_ + "/sensor_at_scan";
    scan_.publish(*msg);
  }
  void freePaths(sensor_msgs::PointCloud2Ptr msg) {
    if (free_.getNumSubscribers()) {
      msg->header.frame_id = name_ + "/vehicle";
      free_.publish(msg);
    }
  }
  void path(nav_msgs::Path msg) {
    msg.header.frame_id = name_ + "/vehicle";
    for (auto& pose : msg.poses) pose.header = msg.header;
    path_.publish(msg);
  }
  void command(geometry_msgs::TwistStamped msg) {
    msg.header.frame_id = name_ + "/vehicle";
    cmd_.publish(msg);
  }
  void goal(const geometry_msgs::PointStamped& msg) {
    if (msg.header.frame_id != "map" || !std::isfinite(msg.point.x) || !std::isfinite(msg.point.y)) {
      ROS_WARN("Navigation goals require finite map coordinates");
      return;
    }
    target_ = msg;
  }
  void repeatGoal(const ros::TimerEvent&) {
    if (target_.header.frame_id.empty()) return;
    target_.header.stamp = ros::Time::now();
    goal_.publish(target_);
  }
  ros::NodeHandle nh_;
  std::string name_;
  tf2_ros::TransformBroadcaster tf_;
  ros::Time last_lidar_stamp_, last_odom_stamp_, last_scan_stamp_;
  ros::Publisher model_, odom_, scan_odom_, scan_, registered_, path_, free_, cmd_, goal_;
  ros::Subscriber model_in_, odom_in_, scan_odom_in_, registered_in_, scan_in_;
  ros::Subscriber path_in_, free_in_, cmd_in_, goal_in_;
  geometry_msgs::PointStamped target_;
  ros::Timer timer_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "ade_v1_bridge");
  Bridge bridge{ros::NodeHandle()};
  ros::spin();
}
