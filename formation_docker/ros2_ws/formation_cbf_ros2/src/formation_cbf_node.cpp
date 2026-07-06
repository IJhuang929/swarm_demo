// formation_cbf_node
//
// Runs on EACH drone's Pi independently (distributed architecture -- no
// single point of failure on the ground station for in-flight collision
// avoidance). Reads:
//   - /vrpn_mocap/<name>/pose_reliable  for every drone in `drone_names`
//     (published domain-wide by the ground station's vrpn_mocap + qos_relay,
//      see the existing pipeline doc -- no extra wiring needed here)
// Writes (only for `self_name`, only when role == follower):
//   - /<self_name>/fmu/in/offboard_control_mode
//   - /<self_name>/fmu/in/trajectory_setpoint
//
// This node does NOT handle arming / mode switching / takeoff sequencing.
// That is a separate, explicit "takeoff_coordinator" responsibility (Stage 1
// in the verification plan) so a bug here can't accidentally arm anything.
//
// role == leader: node stays fully passive (no publishing at all). MAV1 is
// flown by the RC pilot; this executable can still run on its Pi for
// consistency / future logging, but does no control work.

#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "px4_msgs/msg/offboard_control_mode.hpp"
#include "px4_msgs/msg/trajectory_setpoint.hpp"

#include "formation_cbf_core/laplacian_consensus.hpp"
#include "formation_cbf_core/cbf_qp_solver.hpp"

using namespace std::chrono_literals;
using formation_cbf_core::AirframeSpec;
using formation_cbf_core::CbfConfig;
using formation_cbf_core::FormationSlot;
using formation_cbf_core::HeadingFilter;
using formation_cbf_core::LeaderState;
using formation_cbf_core::Neighbor;

namespace {

struct TrackedPose {
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
  rclcpp::Time stamp;
  bool has_data = false;
};

}  // namespace

class FormationCbfNode : public rclcpp::Node {
 public:
  FormationCbfNode() : Node("formation_cbf_node") {
    self_name_ = declare_parameter<std::string>("self_name", "MAV2");
    role_ = declare_parameter<std::string>("role", "follower");  // "leader" | "follower"
    leader_name_ = declare_parameter<std::string>("leader_name", "MAV1");
    drone_names_ = declare_parameter<std::vector<std::string>>(
        "drone_names", std::vector<std::string>{"MAV1", "MAV2", "MAV3"});

    std::vector<double> slot_offset = declare_parameter<std::vector<double>>(
        "formation_slot_offset", std::vector<double>{-2.0, 1.5, 0.0});
    slot_.body_frame_offset = Eigen::Vector3d(slot_offset[0], slot_offset[1], slot_offset[2]);

    cbf_cfg_.alpha = declare_parameter<double>("cbf_alpha", 2.0);
    cbf_cfg_.max_speed_mps = declare_parameter<double>("max_speed_mps", 2.0);
    kp_ = declare_parameter<double>("position_gain_kp", 1.0);
    pose_timeout_ms_ = declare_parameter<int>("pose_timeout_ms", 300);
    control_rate_hz_ = declare_parameter<double>("control_rate_hz", 20.0);

    // --- Heterogeneous-airframe safety envelope params ---
    // safety_margin_m: extra buffer beyond the two vehicles' physical prop
    // radii, to absorb mocap jitter + control latency + general engineering
    // margin. vertical_safety_multiplier widens the vertical envelope
    // beyond horizontal (downwash risk starts before actual contact).
    safety_margin_m_ = declare_parameter<double>("safety_margin_m", 0.5);
    vertical_safety_multiplier_ = declare_parameter<double>("vertical_safety_multiplier", 1.4);

    // Parallel arrays, indexed the SAME order as drone_names_. ROS2 params
    // don't support map<string,double> directly, so this is the pragmatic
    // way to give each drone its own prop_radius_m / prop_plane_z_offset_m
    // without one param per drone name.
    // Defaults below assume drone_names default order [MAV1, MAV2, MAV3]
    // with MAV1 = 250-class (leader), MAV2/MAV3 = 450-class (followers).
    // TODO: replace 0.0 prop_plane_z_offset_m defaults with your measured
    // marker-to-propeller-plane distance for each frame (see AirframeSpec
    // doc comment in cbf_qp_solver.hpp for how to measure it).
    std::vector<double> prop_radii = declare_parameter<std::vector<double>>(
        "drone_prop_radii_m", std::vector<double>{0.09, 0.13, 0.13});
    std::vector<double> prop_z_offsets = declare_parameter<std::vector<double>>(
        "drone_prop_plane_z_offsets_m", std::vector<double>{0.0, 0.0, 0.0});

    if (prop_radii.size() != drone_names_.size() || prop_z_offsets.size() != drone_names_.size()) {
      RCLCPP_ERROR(get_logger(),
                   "drone_prop_radii_m / drone_prop_plane_z_offsets_m size must match "
                   "drone_names (%zu) -- got %zu / %zu. Using 450-class defaults for all.",
                   drone_names_.size(), prop_radii.size(), prop_z_offsets.size());
      prop_radii.assign(drone_names_.size(), 0.13);
      prop_z_offsets.assign(drone_names_.size(), 0.0);
    }
    for (size_t i = 0; i < drone_names_.size(); ++i) {
      airframe_specs_[drone_names_[i]] = AirframeSpec{prop_radii[i], prop_z_offsets[i]};
    }

    RCLCPP_INFO(get_logger(), "self=%s role=%s leader=%s (%zu drones tracked)",
                self_name_.c_str(), role_.c_str(), leader_name_.c_str(),
                drone_names_.size());

    for (const auto& name : drone_names_) {
      auto qos = rclcpp::QoS(10).reliable();
      poses_[name] = TrackedPose{};
      auto cb = [this, name](geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        this->pose_callback(name, msg);
      };
      pose_subs_.push_back(create_subscription<geometry_msgs::msg::PoseStamped>(
          "/vrpn_mocap/" + name + "/pose_reliable", qos, cb));
    }

    if (role_ == "follower") {
      offboard_mode_pub_ = create_publisher<px4_msgs::msg::OffboardControlMode>(
          "/" + self_name_ + "/fmu/in/offboard_control_mode", 10);
      setpoint_pub_ = create_publisher<px4_msgs::msg::TrajectorySetpoint>(
          "/" + self_name_ + "/fmu/in/trajectory_setpoint", 10);

      const auto period = std::chrono::duration<double>(1.0 / control_rate_hz_);
      timer_ = create_wall_timer(
          std::chrono::duration_cast<std::chrono::milliseconds>(period),
          std::bind(&FormationCbfNode::control_loop, this));
    } else {
      RCLCPP_WARN(get_logger(),
                  "role=leader: this node will NOT publish any setpoints. "
                  "MAV1 is flown by the RC pilot.");
    }
  }

 private:
  void pose_callback(const std::string& name,
                      geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    auto& tp = poses_[name];
    const rclcpp::Time now(msg->header.stamp);
    Eigen::Vector3d new_pos(msg->pose.position.x, msg->pose.position.y,
                            msg->pose.position.z);
    if (tp.has_data) {
      const double dt = (now - tp.stamp).seconds();
      if (dt > 1e-4) {
        tp.velocity = (new_pos - tp.position) / dt;
      }
    }
    tp.position = new_pos;
    tp.stamp = now;
    tp.has_data = true;
  }

  bool pose_is_fresh(const TrackedPose& tp) const {
    if (!tp.has_data) return false;
    const double age_ms = (this->now() - tp.stamp).seconds() * 1000.0;
    return age_ms <= pose_timeout_ms_;
  }

  void control_loop() {
    const auto& self_tp = poses_.at(self_name_);
    const auto& leader_tp = poses_.at(leader_name_);

    // --- Fail-safe check: if OUR pose or the LEADER's pose is stale, do
    // not publish a setpoint at all. Missing offboard setpoints for long
    // enough makes PX4 fall back out of OFFBOARD on its own; we additionally
    // log loudly here so it shows up in flight logs / ground station console.
    if (!pose_is_fresh(self_tp) || !pose_is_fresh(leader_tp)) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
                             "STALE POSE (self_fresh=%d, leader_fresh=%d) "
                             "-- withholding setpoint, PX4 should exit OFFBOARD",
                             pose_is_fresh(self_tp), pose_is_fresh(leader_tp));
      return;
    }

    heading_filter_.update(leader_tp.velocity.head<2>(), 1.0 / control_rate_hz_);
    LeaderState leader_state{leader_tp.position, heading_filter_.heading_rad()};

    const Eigen::Vector3d desired_pos =
        formation_cbf_core::desired_follower_position(leader_state, slot_);
    const Eigen::Vector3d nominal_vel = kp_ * (desired_pos - self_tp.position);

    std::vector<Neighbor> neighbors;
    const AirframeSpec& self_spec = airframe_specs_.at(self_name_);
    for (const auto& name : drone_names_) {
      if (name == self_name_) continue;
      const auto& other = poses_.at(name);
      if (!pose_is_fresh(other)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                              "neighbor %s pose stale, skipping it in CBF this cycle "
                              "(NOTE: evaluate whether this should instead trigger LOITER)",
                              name.c_str());
        continue;
      }
      const AirframeSpec& other_spec = airframe_specs_.at(name);
      const Eigen::Vector3d mocap_relpos = other.position - self_tp.position;
      const Eigen::Vector3d prop_relpos =
          formation_cbf_core::prop_plane_relative_position(mocap_relpos, self_spec, other_spec);
      const auto envelope = formation_cbf_core::combined_safety_envelope(
          self_spec, other_spec, safety_margin_m_, vertical_safety_multiplier_);

      Neighbor n;
      n.relative_position = prop_relpos;
      n.relative_velocity = other.velocity - nominal_vel;  // velocity unaffected by the
                                                             // static marker/prop-plane offset
      n.envelope = envelope;
      neighbors.push_back(n);
    }

    const auto result = formation_cbf_core::solve_safe_velocity(nominal_vel, neighbors, cbf_cfg_);
    if (!result.solved) {
      RCLCPP_ERROR(get_logger(), "CBF QP FAILED TO SOLVE -- withholding setpoint this cycle");
      return;
    }

    publish_offboard_heartbeat();
    publish_velocity_setpoint(result.safe_velocity);
  }

  void publish_offboard_heartbeat() {
    px4_msgs::msg::OffboardControlMode msg{};
    msg.timestamp = now_us();
    msg.position = false;
    msg.velocity = true;
    msg.acceleration = false;
    msg.attitude = false;
    msg.body_rate = false;
    offboard_mode_pub_->publish(msg);
  }

  void publish_velocity_setpoint(const Eigen::Vector3d& vel) {
    px4_msgs::msg::TrajectorySetpoint msg{};
    msg.timestamp = now_us();
    msg.position = {NAN, NAN, NAN};
    msg.velocity = {static_cast<float>(vel.x()), static_cast<float>(vel.y()),
                    static_cast<float>(vel.z())};
    msg.acceleration = {NAN, NAN, NAN};
    msg.yaw = NAN;
    msg.yawspeed = NAN;
    setpoint_pub_->publish(msg);
  }

  uint64_t now_us() const {
    return static_cast<uint64_t>(this->now().nanoseconds() / 1000);
  }

  // params
  std::string self_name_, role_, leader_name_;
  std::vector<std::string> drone_names_;
  FormationSlot slot_;
  CbfConfig cbf_cfg_;
  double kp_;
  int pose_timeout_ms_;
  double control_rate_hz_;
  double safety_margin_m_;
  double vertical_safety_multiplier_;
  std::map<std::string, AirframeSpec> airframe_specs_;

  // state
  std::map<std::string, TrackedPose> poses_;
  HeadingFilter heading_filter_{0.5};

  // ROS interfaces
  std::vector<rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr> pose_subs_;
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_mode_pub_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr setpoint_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FormationCbfNode>());
  rclcpp::shutdown();
  return 0;
}
