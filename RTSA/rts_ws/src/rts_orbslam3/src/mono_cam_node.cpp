#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.hpp>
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
  MonoCamNode() : Node("mono_cam_node")
  {
    //
    // ===== PARAMETERS =====
    //
    declare_parameter<std::string>("voc_file", "ORBvoc.txt");
    declare_parameter<std::string>("settings_file", "cam0_orb.yaml");
    declare_parameter<bool>("use_viewer", false);

    declare_parameter<std::string>("image_topic", "/rtsa/left/image_raw");

    declare_parameter<std::string>("odom_topic", "/vslam/odom");
    declare_parameter<bool>("publish_tf", true);
    declare_parameter<std::string>("frame_id", "odom");
    declare_parameter<std::string>("child_frame_id", "base_link");

    declare_parameter<double>("pose_pub_hz", 20.0);

    // ORB Extractor
    declare_parameter<int>("nFeatures", 2000);
    declare_parameter<double>("scaleFactor", 1.2);
    declare_parameter<int>("nLevels", 8);
    declare_parameter<int>("iniThFAST", 8);
    declare_parameter<int>("minThFAST", 5);


    //
    // ===== LOAD PARAMS =====
    //
    auto voc = get_parameter("voc_file").as_string();
    auto cfg = get_parameter("settings_file").as_string();
    bool viewer = get_parameter("use_viewer").as_bool();
    std::string topic = get_parameter("image_topic").as_string();

    int nFeatures = get_parameter("nFeatures").as_int();
    double scaleFactor = get_parameter("scaleFactor").as_double();
    int nLevels = get_parameter("nLevels").as_int();
    int iniFAST = get_parameter("iniThFAST").as_int();
    int minFAST = get_parameter("minThFAST").as_int();


    RCLCPP_INFO(
      get_logger(),
      "\n=== MonoCamNode Parameters ===\n"
      "VOC: %s\nSettings: %s\n"
      "Image topic: %s\n"
      "ORB: nFeatures=%d scale=%.2f nLevels=%d FAST=(ini=%d min=%d)\n",
      voc.c_str(), cfg.c_str(), topic.c_str(),
      nFeatures, scaleFactor, nLevels, iniFAST, minFAST
    );


    //
    // ===== MONO TRACKER =====
    //
    tracker_ = std::make_unique<rts_orbslam3::MonoTracker>(
      voc, cfg, viewer,
      nFeatures, (float)scaleFactor, nLevels, iniFAST, minFAST
    );
    tracker_->start();


    //
    // ===== IMAGE SUBSCRIBER =====
    //
    sub_ = create_subscription<sensor_msgs::msg::Image>(
      topic, rclcpp::SensorDataQoS(),
      std::bind(&MonoCamNode::onImage, this, _1)
    );
    RCLCPP_INFO(get_logger(), "Subscribed to image topic '%s'", topic.c_str());


    //
    // ===== ODOM / TF =====
    //
    odom_topic_ = get_parameter("odom_topic").as_string();
    publish_tf_ = get_parameter("publish_tf").as_bool();
    frame_id_ = get_parameter("frame_id").as_string();
    child_frame_id_ = get_parameter("child_frame_id").as_string();

    pub_odom_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic_, 10);

    double hz = get_parameter("pose_pub_hz").as_double();
    if (hz > 0.0)
      pose_timer_ = create_wall_timer(
        std::chrono::milliseconds((int)(1000.0 / hz)),
        std::bind(&MonoCamNode::onPoseTick, this)
      );

    RCLCPP_INFO(get_logger(), "MonoCamNode ready (pose publish %.2f Hz)", hz);
  }

  ~MonoCamNode()
  {
    if (tracker_) tracker_->stop();
  }

  void setupTfBroadcaster()
  {
    if (publish_tf_) {
      tf_broadcaster_ =
        std::make_shared<tf2_ros::TransformBroadcaster>(shared_from_this());
      RCLCPP_INFO(
        get_logger(),
        "TF broadcaster initialized for %s → %s",
        frame_id_.c_str(), child_frame_id_.c_str()
      );
    }
  }

private:

  //
  // ===== IMAGE CALLBACK =====
  //
  void onImage(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    try {
      cv_bridge::CvImageConstPtr cv_ptr =
        cv_bridge::toCvShare(msg, msg->encoding);

      cv::Mat bgr;
      if (msg->encoding == "rgb8") {
        cv::cvtColor(cv_ptr->image, bgr, cv::COLOR_RGB2BGR);
      } else if (cv_ptr->image.channels() == 1) {
        cv::cvtColor(cv_ptr->image, bgr, cv::COLOR_GRAY2BGR);
      } else {
        bgr = cv_ptr->image;
      }

      double t = rclcpp::Time(msg->header.stamp).seconds();

      tracker_->enqueue(bgr, t);

    } catch (const std::exception &e) {
      RCLCPP_WARN(get_logger(), "Image callback exception: %s", e.what());
    }
  }


  //
  // ===== POSE OUTPUT =====
  //
  void onPoseTick()
  {
    Eigen::Matrix4f Tcw;
    if (!tracker_->getLatestPose(Tcw))
      return;

    Eigen::Matrix4f Twc = Tcw.inverse();

    Eigen::Matrix3f R = Twc.block<3,3>(0,0);
    Eigen::Vector3f t = Twc.block<3,1>(0,3);

    Eigen::Quaternionf q(R);

    auto now = this->get_clock()->now();

    //
    // ODOMETRY
    //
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

    //
    // TF
    //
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


  // ===== MEMBERS =====
  std::unique_ptr<rts_orbslam3::MonoTracker> tracker_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;

  // Pose/TF/odom
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  std::string frame_id_;
  std::string child_frame_id_;
  std::string odom_topic_;
  bool publish_tf_{true};

  rclcpp::TimerBase::SharedPtr pose_timer_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MonoCamNode>();
  node->setupTfBroadcaster();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
