#include "rts_orbslam3/mono_tracker.hpp"

#include <System.h>
#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>
#include <sstream>

using namespace rts_orbslam3;

MonoTracker::MonoTracker(const std::string &voc_file,
                         const std::string &settings_yaml,
                         bool use_viewer,
                         int nFeatures,
                         float scaleFactor,
                         int nLevels,
                         int iniThFAST,
                         int minThFAST)
    : nFeatures_(nFeatures),
      scaleFactor_(scaleFactor),
      nLevels_(nLevels),
      iniThFAST_(iniThFAST),
      minThFAST_(minThFAST)
{
  RCLCPP_INFO(
    rclcpp::get_logger("MonoTracker"),
    "\n=== Initializing ORB-SLAM3 ===\n"
    "Vocabulary: %s\n"
    "Settings: %s\n"
    "ORB Params: nFeatures=%d scale=%.2f nLevels=%d FAST=(%d/%d)\n",
    voc_file.c_str(),
    settings_yaml.c_str(),
    nFeatures_, scaleFactor_, nLevels_, iniThFAST_, minThFAST_
  );

  // Construct SLAM system (but don't start the worker yet)
  sys_ = std::make_unique<ORB_SLAM3::System>(
      voc_file, settings_yaml, ORB_SLAM3::System::MONOCULAR, use_viewer);

  // Apply ORB settings override (important!)
  sys_->mpTracker->SetORBExtractorParams(
      nFeatures_, scaleFactor_, nLevels_, iniThFAST_, minThFAST_);

  RCLCPP_INFO(rclcpp::get_logger("MonoTracker"), "ORB extractor parameters applied.");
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
  if (!running_)
    return;

  ImageItem it{bgr.clone(), timestamp_sec};
  {
    std::lock_guard<std::mutex> lk(mtx_);
    q_.push(std::move(it));
  }
  cv_.notify_all();
}

void MonoTracker::saveKeyframeTrajectory(const std::string &path)
{
  if (sys_)
    sys_->SaveKeyFrameTrajectoryTUM(path);
}

void MonoTracker::saveCameraTrajectory(const std::string &path)
{
  if (sys_)
    sys_->SaveTrajectoryTUM(path);
}

// Helper: convert Sophus Tcw or cv::Mat to Eigen
namespace {

template <typename T>
auto toEigen4x4(const T &poseMat) -> decltype(poseMat.matrix(), Eigen::Matrix4f())
{
  return poseMat.matrix().cast<float>();
}

Eigen::Matrix4f toEigen4x4(const cv::Mat &m)
{
  CV_Assert(m.rows == 4 && m.cols == 4);

  Eigen::Matrix4f M = Eigen::Matrix4f::Identity();
  if (m.type() == CV_32F) {
    for (int r = 0; r < 4; r++)
      for (int c = 0; c < 4; c++)
        M(r, c) = m.at<float>(r, c);
  } else {
    for (int r = 0; r < 4; r++)
      for (int c = 0; c < 4; c++)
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

      if (!running_)
        break;

      item = std::move(q_.front());
      q_.pop();
    }

    //
    // Convert BGR → RGB (ORB-SLAM3 expects RGB)
    //
    cv::Mat rgb;
    if (item.img_bgr.channels() == 3) {
      cv::cvtColor(item.img_bgr, rgb, cv::COLOR_BGR2RGB);
    } else if (item.img_bgr.channels() == 1) {
      cv::cvtColor(item.img_bgr, rgb, cv::COLOR_GRAY2RGB);
    } else {
      rgb = item.img_bgr.clone();
    }

    RCLCPP_DEBUG(
      rclcpp::get_logger("MonoTracker"),
      "Processing frame t=%.6f size=%dx%d",
      item.timestamp, rgb.cols, rgb.rows
    );

    //
    // Run ORB-SLAM3
    //
    auto Tcw_raw = sys_->TrackMonocular(rgb, item.timestamp);

    Eigen::Matrix4f Tcw;
    try {
      Tcw = toEigen4x4(Tcw_raw);
    }
    catch (...) {
      RCLCPP_WARN(
        rclcpp::get_logger("MonoTracker"),
        "TrackMonocular returned invalid pose at time %.6f",
        item.timestamp
      );
      continue;
    }

    //
    // Store latest pose
    //
    {
      std::lock_guard<std::mutex> lk(pose_mtx_);
      T_cw_ = Tcw;
      have_pose_ = true;
    }

    RCLCPP_DEBUG(
      rclcpp::get_logger("MonoTracker"),
      "Pose updated at t=%.6f",
      item.timestamp
    );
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
