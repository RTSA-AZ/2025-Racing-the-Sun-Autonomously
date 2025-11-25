#pragma once

#include <memory>
#include <string>
#include <thread>
#include <atomic>
#include <mutex>
#include <queue>

#include <opencv2/opencv.hpp>
#include <Eigen/Dense>
#include <condition_variable>

namespace ORB_SLAM3 { class System; }

namespace rts_orbslam3 {

struct ImageItem {
  cv::Mat img_bgr;
  double timestamp;
};

class MonoTracker {
public:
  MonoTracker(const std::string &voc_file,
              const std::string &settings_yaml,
              bool use_viewer);

  ~MonoTracker();

  void start();
  void stop();
  void enqueue(const cv::Mat &bgr, double timestamp_sec);

  bool getLatestPose(Eigen::Matrix4f &T_cw_out);

  void saveKeyframeTrajectory(const std::string &path);
  void saveCameraTrajectory(const std::string &path);

private:
  void worker();

  std::unique_ptr<ORB_SLAM3::System> sys_;
  std::thread th_;
  std::mutex mtx_;
  std::condition_variable_any cv_;
  std::queue<ImageItem> q_;
  std::atomic<bool> running_{false};

  std::mutex pose_mtx_;
  bool have_pose_{false};
  Eigen::Matrix4f T_cw_{Eigen::Matrix4f::Identity()};
};

} // namespace rts_orbslam3
