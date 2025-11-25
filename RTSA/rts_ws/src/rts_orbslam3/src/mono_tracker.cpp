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
  RCLCPP_INFO(
    rclcpp::get_logger("MonoTracker"),
    "Loading ORB-SLAM3 vocabulary '%s' with settings '%s'",
    voc_file.c_str(),
    settings_yaml.c_str()
  );

  sys_ = std::make_unique<ORB_SLAM3::System>(
      voc_file, settings_yaml, ORB_SLAM3::System::MONOCULAR, use_viewer);
}

MonoTracker::~MonoTracker()
{
  stop();
}

void MonoTracker::start()
{
  if (running_.exchange(true))
    return;

  RCLCPP_INFO(rclcpp::get_logger("MonoTracker"), "Spawning worker thread");
  th_ = std::thread(&MonoTracker::worker, this);
}

void MonoTracker::stop()
{
  if (!running_.exchange(false))
    return;

  RCLCPP_INFO(rclcpp::get_logger("MonoTracker"), "Stopping worker thread");

  {
    std::lock_guard<std::mutex> lk(mtx_);
  }
  cv_.notify_all();

  if (th_.joinable())
    th_.join();

  if (sys_)
    sys_->Shutdown();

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

namespace {

template <typename T>
auto toEigen4x4(const T &poseMat)
{
  return poseMat.matrix().template cast<float>();
}

Eigen::Matrix4f toEigen4x4(const cv::Mat &m)
{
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
      cv_.wait(lk, [&]() { return !running_ || !q_.empty(); });

      if (!running_) break;

      item = std::move(q_.front());
      q_.pop();
    }

    cv::Mat rgb;
    if (item.img_bgr.channels() == 3)
      cv::cvtColor(item.img_bgr, rgb, cv::COLOR_BGR2RGB);
    else if (item.img_bgr.channels() == 1)
      cv::cvtColor(item.img_bgr, rgb, cv::COLOR_GRAY2RGB);
    else
      rgb = item.img_bgr.clone();

    auto T_raw = sys_->TrackMonocular(rgb, item.timestamp);

    Eigen::Matrix4f Tcw;
    try {
      Tcw = toEigen4x4(T_raw);
    } catch (...) {
      continue;
    }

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
  if (!have_pose_)
    return false;

  T_cw_out = T_cw_;
  return true;
}

void MonoTracker::saveKeyframeTrajectory(const std::string &path)
{
  if (sys_) sys_->SaveKeyFrameTrajectoryTUM(path);
}

void MonoTracker::saveCameraTrajectory(const std::string &path)
{
  if (sys_) sys_->SaveTrajectoryTUM(path);
}
