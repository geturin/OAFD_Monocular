// Gazebo velocity-servo model of the Tello SDK. Gazebo handles mass, contacts,
// camera rendering and downward ray intersections. No ground truth is published
// by this plugin to the navigation stack.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <geometry_msgs/Twist.h>
#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_srvs/Trigger.h>

namespace gazebo {
class OafdVehicle : public ModelPlugin {
 public:
  void Load(physics::ModelPtr model, sdf::ElementPtr) override {
    if (!ros::isInitialized()) {
      gzerr << "Start Gazebo through gazebo_ros" << std::endl;
      return;
    }
    link_ = model->GetLink("body");
    nh_.reset(new ros::NodeHandle());
    if (!nh_->getParam("/oafd/velocity_tau", tau_) || !std::isfinite(tau_) || tau_ <= 0.) {
      gzerr << "Set a positive /oafd/velocity_tau in seconds (see gazebo.launch)" << std::endl;
      nh_.reset();
      return;
    }
    nh_->setCallbackQueue(&queue_);
    command_ = nh_->subscribe("/cmd_vel", 1, &OafdVehicle::command, this);
    takeoff_ = nh_->advertiseService("/oafd/takeoff", &OafdVehicle::takeoff, this);
    land_ = nh_->advertiseService("/oafd/land", &OafdVehicle::land, this);
    flight_ = nh_->advertise<std_msgs::Bool>("/oafd/airborne", 1, true);
    state(Mode::Ground);
    update_ = event::Events::ConnectWorldUpdateBegin(
        [this](const common::UpdateInfo& info) { step(info.simTime.Double()); });
  }

  void Reset() override {
    if (nh_) state(Mode::Ground);
  }

 private:
  enum class Mode { Ground, Climb, Flying, Land };
  using Clock = std::chrono::steady_clock;
  void state(Mode mode) {
    mode_ = mode;
    target_ = geometry_msgs::Twist();
    std_msgs::Bool msg;
    msg.data = mode == Mode::Flying;
    flight_.publish(msg);
  }
  bool takeoff(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response) {
    response.success = mode_ == Mode::Ground;
    response.message = response.success ? "Climbing" : "Already active";
    if (response.success) state(Mode::Climb);
    return true;
  }
  bool land(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response) {
    if (mode_ != Mode::Ground) state(Mode::Land);
    response.success = true;
    response.message = "Landing";
    return true;
  }

  void command(const geometry_msgs::TwistConstPtr& msg) {
    if (mode_ != Mode::Flying) return;
    const auto& v = msg->linear;
    if (!std::isfinite(v.x + v.y + v.z + msg->angular.z)) {
      target_ = geometry_msgs::Twist();
      return;
    }
    target_ = *msg;
    last_ = now_;
    wall_ = Clock::now();
  }

  void step(double seconds) {
    now_ = seconds;
    queue_.callAvailable(ros::WallDuration(0));
    if (mode_ == Mode::Ground) return;
    auto pose = link_->WorldPose();
    const double z = pose.Pos().Z();
    if (mode_ == Mode::Climb && z >= 0.98) state(Mode::Flying);
    if (mode_ == Mode::Land && z <= 0.065) {
      state(Mode::Ground);
      return;
    }
    if (now_ - last_ > 0.25 || now_ < last_ ||
        Clock::now() - wall_ > std::chrono::milliseconds(400))
      target_ = geometry_msgs::Twist();
    const auto& v = target_.linear;
    double vz = std::clamp(v.z, -0.30, 0.30);
    if (mode_ == Mode::Climb) vz = std::clamp(2.0 * (1.0 - z), 0., 0.25);
    if (mode_ == Mode::Land) vz = -0.22;
    using Vec = ignition::math::Vector3d;
    ignition::math::Quaterniond heading(0., 0., pose.Rot().Yaw());
    Vec desired = heading.RotateVector(Vec(std::clamp(v.x, -0.5, 0.5),
                                           std::clamp(v.y, -0.5, 0.5), vz));
    // Closed-loop approximation: tau * dv/dt + v = v_command.
    // Apply force to the rigid body so gravity, inertia and contacts still act.
    Vec accel = (desired - link_->WorldLinearVel()) / tau_;
    if (accel.Length() > 1.6) accel = accel.Normalized() * 1.6;
    link_->AddForce((accel - link_->GetWorld()->Gravity()) * link_->GetInertial()->Mass());
    // A simplified inner attitude loop keeps the front camera level.
    link_->SetAngularVel(Vec(-6 * pose.Rot().Roll(), -6 * pose.Rot().Pitch(),
                             std::clamp(target_.angular.z, -0.8, 0.8)));
  }

  Mode mode_ = Mode::Ground;
  double tau_ = 0;
  double now_ = 0, last_ = 0;
  Clock::time_point wall_{};
  physics::LinkPtr link_;
  ros::CallbackQueue queue_;
  std::unique_ptr<ros::NodeHandle> nh_;
  ros::Subscriber command_;
  ros::Publisher flight_;
  ros::ServiceServer takeoff_, land_;
  geometry_msgs::Twist target_;
  event::ConnectionPtr update_;
};
GZ_REGISTER_MODEL_PLUGIN(OafdVehicle)
}  // namespace gazebo
