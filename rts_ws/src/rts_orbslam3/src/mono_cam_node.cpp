#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <Eigen/Dense>

#include <opencv2/opencv.hpp>
#include <string>
#include <memory>

#include "rts_orbslam3/mono_tracker.hpp"

using std::placeholders::_1;

class MonoCamNode : public rclcpp::Node {
public:
  MonoCamNode();
  ~MonoCamNode() override;

  void postConstruct();

private:
  void onGrab();
  void onImage(const sensor_msgs::msg::Image::SharedPtr msg);
  void onPoseTick();

  std::unique_ptr<rts_orbslam3::MonoTracker> tracker_;
  bool use_v4l2_{false};
  std::string v4l2_device_;
  std::string image_topic_;
  int frame_width_{1280};
  int frame_height_{720};
  int fps_{30};
  double pose_hz_{20.0};

  cv::VideoCapture cap_;
  rclcpp::TimerBase::SharedPtr grab_timer_;
  rclcpp::TimerBase::SharedPtr pose_timer_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
  std::string save_kf_;
  std::string save_cam_;

  std::string odom_topic_;
  std::string frame_id_;
  std::string child_frame_id_;
  bool publish_tf_{true};
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

MonoCamNode::MonoCamNode() : Node("mono_cam_node")
{
  declare_parameter<std::string>("voc_file", "ORBvoc.txt");
  declare_parameter<std::string>("settings_file", "cam_center_orb.yaml");
  declare_parameter<bool>("use_viewer", false);
  declare_parameter<bool>("use_v4l2", false);
  declare_parameter<std::string>("image_topic", "/cam_center/image_raw");
  declare_parameter<std::string>("v4l2_device", "/dev/video1");
  declare_parameter<int>("frame_width", 1280);
  declare_parameter<int>("frame_height", 720);
  declare_parameter<int>("fps", 30);
  declare_parameter<std::string>("save_kf_traj", "");
  declare_parameter<std::string>("save_cam_traj", "");
  declare_parameter<std::string>("odom_topic", "/slam/odom");
  declare_parameter<bool>("publish_tf", true);
  declare_parameter<std::string>("frame_id", "map");
  declare_parameter<std::string>("child_frame_id", "camera");
  declare_parameter<double>("pose_pub_hz", 20.0);

  auto voc = get_parameter("voc_file").as_string();
  auto cfg = get_parameter("settings_file").as_string();
  bool viewer = get_parameter("use_viewer").as_bool();

  tracker_ = std::make_unique<rts_orbslam3::MonoTracker>(voc, cfg, viewer);
  tracker_->start();

  use_v4l2_ = get_parameter("use_v4l2").as_bool();
  v4l2_device_ = get_parameter("v4l2_device").as_string();
  frame_width_ = get_parameter("frame_width").as_int();
  frame_height_ = get_parameter("frame_height").as_int();
  fps_ = get_parameter("fps").as_int();
  image_topic_ = get_parameter("image_topic").as_string();

  save_kf_ = get_parameter("save_kf_traj").as_string();
  save_cam_ = get_parameter("save_cam_traj").as_string();

  odom_topic_ = get_parameter("odom_topic").as_string();
  pub_odom_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic_, 10);
  publish_tf_ = get_parameter("publish_tf").as_bool();
  frame_id_ = get_parameter("frame_id").as_string();
  child_frame_id_ = get_parameter("child_frame_id").as_string();
  pose_hz_ = get_parameter("pose_pub_hz").as_double();
}

MonoCamNode::~MonoCamNode()
{
  if (tracker_) {
    if (!save_kf_.empty()) tracker_->saveKeyframeTrajectory(save_kf_);
    if (!save_cam_.empty()) tracker_->saveCameraTrajectory(save_cam_);
    tracker_->stop();
  }
}

void MonoCamNode::postConstruct()
{
  if (publish_tf_) {
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(
        this->get_node_base_interface(),
        this->get_node_clock_interface(),
        this->get_node_logging_interface(),
        this->get_node_topics_interface());
  }

  if (use_v4l2_) {
    cap_.open(v4l2_device_, cv::CAP_V4L2);
    if (!cap_.isOpened()) {
      RCLCPP_FATAL(get_logger(), "Failed to open device %s", v4l2_device_.c_str());
      rclcpp::shutdown();
      return;
    }
    cap_.set(cv::CAP_PROP_FRAME_WIDTH, frame_width_);
    cap_.set(cv::CAP_PROP_FRAME_HEIGHT, frame_height_);
    cap_.set(cv::CAP_PROP_FPS, fps_);
    grab_timer_ = create_wall_timer(
        std::chrono::milliseconds(1000 / std::max(1, fps_)),
        std::bind(&MonoCamNode::onGrab, this));
  } else {
    sub_ = create_subscription<sensor_msgs::msg::Image>(
        image_topic_, rclcpp::SensorDataQoS(),
        std::bind(&MonoCamNode::onImage, this, _1));
  }

  if (pose_hz_ > 0.0) {
    pose_timer_ = create_wall_timer(
        std::chrono::milliseconds(static_cast<int>(1000.0 / pose_hz_)),
        std::bind(&MonoCamNode::onPoseTick, this));
  }
}

void MonoCamNode::onGrab()
{
  cv::Mat frame;
  if (!cap_.read(frame)) return;
  double t = now().seconds();
  tracker_->enqueue(frame, t);
}

void MonoCamNode::onImage(const sensor_msgs::msg::Image::SharedPtr msg)
{
  try {
    cv_bridge::CvImageConstPtr cv_ptr = cv_bridge::toCvShare(msg, msg->encoding);
    cv::Mat bgr;
    if (cv_ptr->image.channels() == 1) {
      cv::cvtColor(cv_ptr->image, bgr, cv::COLOR_GRAY2BGR);
    } else if (msg->encoding == "rgb8") {
      cv::cvtColor(cv_ptr->image, bgr, cv::COLOR_RGB2BGR);
    } else {
      bgr = cv_ptr->image;
    }
    double t = rclcpp::Time(msg->header.stamp).seconds();
    tracker_->enqueue(bgr, t);
  } catch (const std::exception &e) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Image cb error: %s", e.what());
  }
}

void MonoCamNode::onPoseTick()
{
  Eigen::Matrix4f Tcw;
  if (!tracker_ || !tracker_->getLatestPose(Tcw)) return;
  Eigen::Matrix4f Twc = Tcw.inverse();
  Eigen::Matrix3f R = Twc.block<3,3>(0,0);
  Eigen::Vector3f t = Twc.block<3,1>(0,3);
  Eigen::Quaternionf q(R);

  auto now = this->get_clock()->now();
  nav_msgs::msg::Odometry odom;
  odom.header.stamp = now;
  odom.header.frame_id = frame_id_;
  odom.child_frame_id = child_frame_id_;
  odom.pose.pose.position.x = t.x();
  odom.pose.pose.position.y = t.y();
  odom.pose.pose.position.z = t.z();
  odom.pose.pose.orientation.x = q.x();
  odom.pose.pose.orientation.y = q.y();
  odom.pose.pose.orientation.z = q.z();
  odom.pose.pose.orientation.w = q.w();
  pub_odom_->publish(odom);

  if (publish_tf_ && tf_broadcaster_) {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = now;
    tf.header.frame_id = frame_id_;
    tf.child_frame_id = child_frame_id_;
    tf.transform.translation.x = t.x();
    tf.transform.translation.y = t.y();
    tf.transform.translation.z = t.z();
    tf.transform.rotation.x = q.x();
    tf.transform.rotation.y = q.y();
    tf.transform.rotation.z = q.z();
    tf.transform.rotation.w = q.w();
    tf_broadcaster_->sendTransform(tf);
  }
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MonoCamNode>();
  node->postConstruct();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
