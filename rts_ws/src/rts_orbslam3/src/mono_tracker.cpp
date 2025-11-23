#include "rts_orbslam3/mono_tracker.hpp"

#include <System.h>
#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>
#include <sstream>

using namespace rts_orbslam3;

MonoTracker::MonoTracker(const std::string &voc_file,
                         const std::string &settings_yaml,
                         bool use_viewer)
{
  RCLCPP_INFO(rclcpp::get_logger("MonoTracker"), "Loading ORB-SLAM3 vocabulary '%s' with settings '%s'",
    voc_file.c_str(), settings_yaml.c_str());
  // Constructor only creates the System; worker thread started by start()
  sys_ = std::make_unique<ORB_SLAM3::System>(voc_file, settings_yaml, ORB_SLAM3::System::MONOCULAR, use_viewer);
}

MonoTracker::~MonoTracker()
{
  stop();
}

void MonoTracker::start()
{
  if (running_.exchange(true)) return;
  RCLCPP_INFO(rclcpp::get_logger("MonoTracker"), "Spawning worker thread");
  th_ = std::thread(&MonoTracker::worker, this);
}

void MonoTracker::stop()
{
  if (!running_.exchange(false)) return;
  RCLCPP_INFO(rclcpp::get_logger("MonoTracker"), "Stopping worker thread");
  {
    std::lock_guard<std::mutex> lk(mtx_);
  }
  cv_.notify_all();
  if (th_.joinable()) th_.join();
  if (sys_) sys_->Shutdown();
  RCLCPP_INFO(rclcpp::get_logger("MonoTracker"), "ORB-SLAM3 system shut down");
}

void MonoTracker::enqueue(const cv::Mat &bgr, double timestamp_sec)
{
  if (!running_) return;
  ImageItem it{bgr.clone(), timestamp_sec};
  {
    std::lock_guard<std::mutex> lk(mtx_);
    q_.push(std::move(it));
  }
  cv_.notify_all();
}

void MonoTracker::saveKeyframeTrajectory(const std::string &path)
{
  if (sys_) sys_->SaveKeyFrameTrajectoryTUM(path);
}

void MonoTracker::saveCameraTrajectory(const std::string &path)
{
  if (sys_) sys_->SaveTrajectoryTUM(path);
}

namespace {
// Prefer Sophus-like types exposing matrix()
template <typename T>
auto toMat4f(const T &t) -> decltype(t.matrix(), Eigen::Matrix4f()) {
  return t.matrix();
}

// cv::Mat fallback (expects 4x4, CV_32F or CV_64F)
Eigen::Matrix4f toMat4f(const cv::Mat &m) {
  Eigen::Matrix4f M = Eigen::Matrix4f::Identity();
  CV_Assert(m.rows == 4 && m.cols == 4);
  if (m.type() == CV_32F) {
    for (int r = 0; r < 4; ++r)
      for (int c = 0; c < 4; ++c)
        M(r, c) = m.at<float>(r, c);
  } else {
    for (int r = 0; r < 4; ++r)
      for (int c = 0; c < 4; ++c)
        M(r, c) = static_cast<float>(m.at<double>(r, c));
  }
  return M;
}
} // namespace

void MonoTracker::worker()
{
  RCLCPP_INFO(rclcpp::get_logger("MonoTracker"), "Worker thread running");
  while (running_)
  {
    ImageItem item;
    {
      std::unique_lock<std::mutex> lk(mtx_);
      cv_.wait(lk, [&]{ return !running_ || !q_.empty(); });
      if (!running_) break;
      item = std::move(q_.front());
      q_.pop();
    }

    // Convert BGR to RGB as ORB-SLAM expects RGB
    cv::Mat rgb;
    if (item.img_bgr.channels() == 3) {
      cv::cvtColor(item.img_bgr, rgb, cv::COLOR_BGR2RGB);
    } else if (item.img_bgr.channels() == 1) {
      cv::cvtColor(item.img_bgr, rgb, cv::COLOR_GRAY2RGB);
    } else {
      rgb = item.img_bgr.clone();
    }
    RCLCPP_DEBUG(rclcpp::get_logger("MonoTracker"), "Frame at %.6f, size %dx%d, type %d",
      item.timestamp, rgb.cols, rgb.rows, rgb.type());

    // Feed to ORB-SLAM3 and store latest pose (T_cw)
    auto T = sys_->TrackMonocular(rgb, item.timestamp);
    Eigen::Matrix4f Tcw = toMat4f(T);
    std::ostringstream oss;
    oss << Tcw;
    const std::string pose_str = oss.str();
    RCLCPP_DEBUG(rclcpp::get_logger("MonoTracker"), "TrackMonocular produced pose:\n%s", pose_str.c_str());
    {
      std::lock_guard<std::mutex> lk(pose_mtx_);
      T_cw_ = Tcw;
      have_pose_ = true;
    }
  }
  RCLCPP_INFO(rclcpp::get_logger("MonoTracker"), "Worker thread exiting");
}

bool MonoTracker::getLatestPose(Eigen::Matrix4f &T_cw_out)
{
  std::lock_guard<std::mutex> lk(pose_mtx_);
  if (!have_pose_) return false;
  T_cw_out = T_cw_;
  return true;
}
