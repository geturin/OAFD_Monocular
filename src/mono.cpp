// A small headless adapter for ORB-SLAM3 v0.4. Both outputs use the *same*
// unscaled FLU map. Only the downstream ToF estimator assigns metric units.
#include <System.h>

#include <Eigen/Geometry>
#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/PoseStamped.h>
#include <ros/ros.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/Bool.h>

class Monocular {
 public:
  explicit Monocular(ros::NodeHandle& nh)
      : slam_(nh.param<std::string>("vocabulary", OAFD_VOCABULARY),
              nh.param<std::string>("settings", ""), ORB_SLAM3::System::MONOCULAR, false) {
    // OpenCV right/down/forward to ROS forward/left/up.
    basis_ << 0, 0, 1, -1, 0, 0, 0, -1, 0;
    pose_pub_ = nh.advertise<geometry_msgs::PoseStamped>("/oafd/raw/pose", 2);
    points_pub_ = nh.advertise<sensor_msgs::PointCloud2>("/oafd/raw/points", 2);
    tracking_pub_ = nh.advertise<std_msgs::Bool>("/oafd/tracking", 1, true);
    ready_pub_ = nh.advertise<std_msgs::Bool>("ready", 1, true);
    selected_ = nh.advertise<sensor_msgs::Image>("/oafd/selected_image", 1);
    camera_ = nh.subscribe("/camera/image_raw", 1, &Monocular::track, this,
                           ros::TransportHints().tcpNoDelay());
    std_msgs::Bool ready;
    ready.data = true;
    ready_pub_.publish(ready);
  }

  ~Monocular() { slam_.Shutdown(); }

 private:
  void track(const sensor_msgs::ImageConstPtr& msg) {
    if (msg->header.stamp <= last_) return;
    last_ = msg->header.stamp;
    // Fan out at admission, before tracking. MiDaS runs concurrently and never
    // spends a cycle on a frame dropped from the SLAM input queue.
    selected_.publish(msg);
    auto image = cv_bridge::toCvShare(msg, "bgr8");
    auto tcw = slam_.TrackMonocular(image->image, last_.toSec());
    std_msgs::Bool status;
    status.data = !tcw.empty() && slam_.GetTrackingState() == ORB_SLAM3::Tracking::OK;
    if (!status.data) {
      tracking_pub_.publish(status);
      return;
    }

    ORB_SLAM3::Map* map = nullptr;
    std::vector<Eigen::Vector3f> xyz;
    for (auto* point : slam_.GetTrackedMapPoints()) {
      if (!point || point->isBad()) continue;
      auto* owner = point->GetMap();
      if (!owner || (map && owner != map)) continue;
      map = owner;
      auto p = point->GetWorldPos();
      Eigen::Vector3f raw(p.at<float>(0), p.at<float>(1), p.at<float>(2));
      if (raw.allFinite()) xyz.emplace_back(basis_ * raw);
    }
    status.data = map && xyz.size() >= 8;
    tracking_pub_.publish(status);
    if (!status.data) return;

    Eigen::Matrix3f r;
    Eigen::Vector3f t;
    for (int i = 0; i < 3; ++i) {
      t[i] = tcw.at<float>(i, 3);
      for (int j = 0; j < 3; ++j) r(i, j) = tcw.at<float>(i, j);
    }
    const Eigen::Vector3f position = -basis_ * r.transpose() * t;
    const Eigen::Quaternionf q(basis_ * r.transpose() * basis_.transpose());
    geometry_msgs::PoseStamped pose;
    pose.header.stamp = last_;
    pose.header.frame_id = "orb_map_" + std::to_string(map->GetId());
    pose.pose.position.x = position.x();
    pose.pose.position.y = position.y();
    pose.pose.position.z = position.z();
    pose.pose.orientation.x = q.x();
    pose.pose.orientation.y = q.y();
    pose.pose.orientation.z = q.z();
    pose.pose.orientation.w = q.w();
    pose_pub_.publish(pose);

    sensor_msgs::PointCloud2 cloud;
    cloud.header = pose.header;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2Fields(3, "x", 1, sensor_msgs::PointField::FLOAT32,
                                  "y", 1, sensor_msgs::PointField::FLOAT32,
                                  "z", 1, sensor_msgs::PointField::FLOAT32);
    modifier.resize(xyz.size());
    sensor_msgs::PointCloud2Iterator<float> it(cloud, "x");
    for (const auto& pt : xyz) {
      it[0] = pt.x();
      it[1] = pt.y();
      it[2] = pt.z();
      ++it;
    }
    points_pub_.publish(cloud);
  }

  ORB_SLAM3::System slam_;
  Eigen::Matrix3f basis_;
  ros::Publisher pose_pub_, points_pub_, tracking_pub_, ready_pub_, selected_;
  ros::Subscriber camera_;
  ros::Time last_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "mono");
  ros::NodeHandle nh("~");
  cv::setNumThreads(1);
  Monocular mono(nh);
  ros::spin();
}
