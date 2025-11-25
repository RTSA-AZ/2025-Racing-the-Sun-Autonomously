#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.hpp>


#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "rts_orbslam3/mono_tracker.hpp"

using std::placeholders::_1;
using namespace std::chrono_literals;

class ThreeCamNode : public rclcpp::Node {
public:
  ThreeCamNode() : Node("three_cam_node")
  {
    declare_parameter<std::string>("voc_file", "ORBvoc.txt");
    declare_parameter<std::vector<std::string>>("settings_files", {"cam0_orb.yaml","cam1_orb.yaml","cam2_orb.yaml"});
    declare_parameter<std::vector<std::string>>("image_topics", {"/cam0/image_raw","/cam1/image_raw","/cam2/image_raw"});
    declare_parameter<bool>("use_viewer", false);
    declare_parameter<std::string>("save_kf_traj_dir", "");
    declare_parameter<std::string>("save_cam_traj_dir", "");

    auto voc = get_parameter("voc_file").as_string();
    auto sets = get_parameter("settings_files").as_string_array();
    auto topics = get_parameter("image_topics").as_string_array();
    bool use_viewer = get_parameter("use_viewer").as_bool();

    if (sets.size() != 3 || topics.size() != 3) {
      RCLCPP_FATAL(get_logger(), "settings_files and image_topics must have exactly 3 entries");
      rclcpp::shutdown();
      return;
    }

    for (int i = 0; i < 3; ++i) {
      trackers_[i] = std::make_unique<rts_orbslam3::MonoTracker>(voc, sets[i], use_viewer);
      trackers_[i]->start();
      subs_[i] = create_subscription<sensor_msgs::msg::Image>(
        topics[i], rclcpp::SensorDataQoS(),
        [this, i](const sensor_msgs::msg::Image::SharedPtr msg){ this->onImage(i, msg); });
    }

    save_kf_dir_ = get_parameter("save_kf_traj_dir").as_string();
    save_cam_dir_ = get_parameter("save_cam_traj_dir").as_string();
  }

  ~ThreeCamNode() override
  {
    // Stop in reverse order
    for (int i = 2; i >= 0; --i) {
      if (trackers_[i]) trackers_[i]->stop();
    }

    if (!save_kf_dir_.empty()) {
      trackers_[0]->saveKeyframeTrajectory(save_kf_dir_ + "/cam0_kf.txt");
      trackers_[1]->saveKeyframeTrajectory(save_kf_dir_ + "/cam1_kf.txt");
      trackers_[2]->saveKeyframeTrajectory(save_kf_dir_ + "/cam2_kf.txt");
    }
    if (!save_cam_dir_.empty()) {
      trackers_[0]->saveCameraTrajectory(save_cam_dir_ + "/cam0_cam.txt");
      trackers_[1]->saveCameraTrajectory(save_cam_dir_ + "/cam1_cam.txt");
      trackers_[2]->saveCameraTrajectory(save_cam_dir_ + "/cam2_cam.txt");
    }
  }

private:
  void onImage(int idx, const sensor_msgs::msg::Image::SharedPtr msg)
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
      trackers_[idx]->enqueue(bgr, t);
    }
    catch (const std::exception &e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Image cb error: %s", e.what());
    }
  }

  std::unique_ptr<rts_orbslam3::MonoTracker> trackers_[3];
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subs_[3];
  std::string save_kf_dir_;
  std::string save_cam_dir_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ThreeCamNode>());
  rclcpp::shutdown();
  return 0;
}
