// Copyright 2025 OpenArm Contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <openarm/can/socket/openarm.hpp>
#include <rclcpp/logging.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "openarm_gravity_pd_control/arm_dynamics.hpp"
#include "openarm_gravity_pd_control/drive_feedback_guard.hpp"
#include "openarm_gravity_pd_control/jog_driver_guard.hpp"
#include "openarm_gravity_pd_control/gripper_contact.hpp"
#include "openarm_gravity_pd_control/velocity_feedback.hpp"

namespace openarm_gravity_pd_control {

/// Which arm this controller drives; selects the joint-limit window.
/// Mirrors the `arm_prefix` offset/reflect logic in openarm_description xacro.
enum class ArmSide { kRight, kLeft };

/**
 * Tunable gains for one arm.
 * Defaults are conservative — increase Kp/Kd for stiffer tracking.
 */
struct ArmControlParams {
  /// Decoded velocity calibration, J1..J7 then gripper motor; feedback only.
  VelocityFeedbackScale velocity_feedback_scale{{1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0}};
  /// 2026-12-21 (Claude): J7 is a DM-J4340-2EC (registers PMAX 12.5, VMAX 20,
  /// TMAX 28). true -> J7 uses the compiled DM4340 wire table exactly like J3/J4,
  /// and velocity_feedback_scale[6] must be 2.5 (register VMAX 20 / compiled 8).
  bool j7_dm4340 = false;
  // Opt-in bounded candidate; never changes normal leader or gripper feel.
  bool tracking_assist_enabled = false;
  bool startup_tracking_assist_enabled = false;
  std::vector<double> tracking_assist_kp = {20,30,20,35,12,12,25};
  std::vector<double> tracking_assist_kd = {.5,.5,.4,.6,.2,.2,.3};
  std::vector<double> tracking_assist_limit = {.8,1.5,1.,1.5,.45,.45,.8};
  std::vector<double> kp = {50.0, 50.0, 50.0, 40.0, 8.0, 8.0, 8.0};
  std::vector<double> kd = {2.0,  2.0,  1.5,  1.5,  0.5, 0.5, 0.4};
  std::vector<double> max_joint_vel = {1.0, 1.0, 1.5, 1.5, 2.0, 2.0, 2.0};
  double grav_scale    = 0.95;   ///< Scale gravity torque; < 1 prevents upward drift
  double gripper_kp    = 16.0;
  double gripper_kd    = 0.2;
  /// Optional haptic torque reflected from the remote follower.  It is always
  /// bounded and decays to zero when its local message stream becomes stale.
  bool force_feedback_enabled = false;
  bool gripper_contact_feedback = false;
  double force_feedback_scale = 0.15;
  double force_feedback_filter_alpha = 0.10;
  double force_feedback_timeout_s = 0.05;
  std::vector<double> force_feedback_max_torque = {0.35, 0.35, 0.25, 0.25, 0.15, 0.15, 0.12};
  /// Reproduces the upstream bilateral controller: while enabled, the leader
  /// tracks the remote follower's actual pose using the original leader gains.
  bool bilateral_position_feedback_enabled = false;
  std::vector<double> bilateral_kp = {12.0, 12.0, 8.0, 8.0, 3.0, 3.0, 3.0};
  std::vector<double> bilateral_kd = {0.8, 0.8, 0.5, 0.5, 0.08, 0.08, 0.08};
  double bilateral_gripper_kp = 1.5;
  double bilateral_gripper_kd = 0.1;
  /// Physical travel of the gripper motor [rad].
  /// normalized input 1.0 maps to this angle.
  /// Set to the actual hardware limit to avoid hitting end stops.
  double gripper_max_rad = 3.14159265358979;
  double log_interval_s  = 0.0;   ///< Recv log period [s]; <=0 disables (default)
  double control_dt      = 0.002; ///< Nominal control period [s] (e.g. 1/500)
  /// Linear blend horizon for each new joint_command [s]. 0 disables lerp.
  /// Match upstream IK period (e.g. 0.02 for 50 Hz) to remove ZOH stair-steps.
  double command_interp_s = 0.02;
  /// Explicit opt-in startup homing. This reproduces OpenArm's upstream
  /// AdjustPosition pose; it never writes motor zero offsets.
  bool startup_home = false;
  double startup_home_duration_s = 2.0;
  double startup_home_timeout_s = 15.0;
  double startup_home_tolerance_rad = 0.03;
  /// Upstream openarm_teleop INITIAL_POSITION: J4 is pi/5, all others zero.
  std::vector<double> startup_home_target = {0.0, 0.0, 0.0, 0.6283185307179586,
                                              0.0, 0.0, 0.0};
  /// Used during startup homing and explicit saved-pose return, so a
  /// gravity-compensated leader can move without changing normal FOLLOW feel.
  std::vector<double> startup_home_kp = {30.0, 30.0, 15.0, 15.0, 5.0, 5.0, 5.0};
  std::vector<double> startup_home_kd = {2.2, 2.2, 1.4, 1.4, 0.4, 0.4, 0.4};
};

struct JointStateSnapshot {
  int64_t jog_sample_ns = 0;
  int jog_mode = 0;
  int64_t jog_epoch = 0;
  std::vector<double> position;
  std::vector<double> velocity;
  std::vector<double> effort;
  double gripper_position = 0.0;  ///< finger joint [m], matching /joint_states convention
  double gripper_effort = 0.0;    ///< measured gripper motor torque [Nm]
};

/**
 * Controls a single OpenArm via CAN bus using gravity compensation + PD.
 *
 * On each new joint_command: start a linear segment from current q_cmd → q_target
 * over command_interp_s. Each controlStep samples that segment, then rate-limits
 * toward the sample with max_joint_vel.
 *
 *   τ = Kp·(q_cmd − q_act) + Kd·(0 − dq_act) + τ_gravity
 *
 * Thread safety: setTargetJointState() is safe to call from any thread;
 *               controlStep() must be called from a single control thread.
 */
class ArmController {
public:
  ArmController(const std::string & can_interface,
                const std::string & urdf_path,
                const std::string & root_link,
                const std::string & tip_link,
                ArmSide side,
                const std::string & joint_limits_path,
                const ArmControlParams & params,
                rclcpp::Logger logger);

  ~ArmController();

  /**
   * Initialize KDL dynamics and CAN bus motors.  It normally holds the measured
   * pose; with startup_home enabled it travels to the configured upstream
   * INITIAL_POSITION first.
   * @return true on success.
   */
  bool init(const std::function<bool()> & keep_running = []() {return true;});

  /**
   * Thread-safe update of desired joint positions from a ROS2 topic callback.
   * msg->position[0..6] = 7 arm joints [rad]
   * msg->position[7]    = gripper normalized [0=closed, 1=open]
   */
  void setTargetJointState(const sensor_msgs::msg::JointState::SharedPtr msg);

  /// Set follower contact-torque estimates received on the leader only.
  /// The values must already be expressed in this controller's joint order.
  void setForceFeedback(const std::vector<double> & torque,
                        const std::vector<double> & remote_gripper = {});
  /// Dedicated leader-only bounded return stream. Empty target releases servo.
  void setCollectionTarget(const std::vector<double> & target);
  int collectionMode() const { return collection_mode_.load(); }

  /**
   * Execute one gravity+PD control step.
   * Call at control_dt (default 500 Hz) from a timer or dedicated thread.
   */
  void controlStep();

  /**
   * Keep using the startup pose and startup gains until the distributed
   * leader/follower safety state has reached RUNNING.  This closes the gap
   * between local homing completion and remote ALIGN/RUN acknowledgement.
   */
  bool setStartupHold(bool enabled) {
    if (!enabled && startup_home_failed_.load()) return false;
    startup_hold_active_.store(enabled);
    return true;
  }
  bool startupHomingFailed() const { return startup_home_failed_.load(); }

  /** Refresh feedback without sending MIT commands (supervised safety test only). */
  void feedbackOnlyStep();

  /** Disable all motors (call on node shutdown). */
  void disable();

  bool isInitialized() const { return initialized_; }
  bool getJointStateSnapshot(JointStateSnapshot & snapshot) const;

private:
  void applyPositionLimits(std::vector<double> & positions) const;
  void homeToZeroInterpolated(double duration_s, double timeout_s, double tolerance_rad,
                             const std::function<bool()> & keep_running);
  /// Run one control step toward an optional direct target; nullptr uses ROS commands.
  void executeControlStep(const std::vector<double> * direct_target);

  std::string can_interface_;
  ArmControlParams params_;
  rclcpp::Logger logger_ = rclcpp::get_logger("arm_controller");

  std::unique_ptr<ArmDynamics> dynamics_;
  openarm::can::socket::OpenArm * openarm_ = nullptr;

  std::vector<double> target_positions_;   ///< Latest joint_command [rad]
  std::vector<double> interp_from_;        ///< Segment start (q_cmd at new-target edge)
  std::vector<double> interp_to_;          ///< Segment end (clamped target)
  std::vector<double> command_positions_;  ///< Rate-limited motor commands [rad]
  double target_gripper_ = 1.0;            ///< Desired gripper [0=closed, 1=open]; default open
  std::mutex target_mutex_;
  JogDriverGuard jog_;
  const int64_t jog_epoch_ = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
  bool jog_reacquire_ = false;
  double last_gripper_command_ = -1.0;  // Control-loop thread only.
  bool new_target_pending_ = false;
  std::mutex force_feedback_mutex_;
  std::vector<double> force_feedback_target_;
  std::vector<double> force_feedback_filtered_;
  double gripper_force_feedback_target_ = 0.0;
  double gripper_force_feedback_filtered_ = 0.0;
  double remote_gripper_q_ = 0.0;
  bool remote_gripper_valid_ = false;
  GripperContact gripper_contact_;
  std::chrono::steady_clock::time_point force_feedback_time_{};
  bool initialized_ = false;
  DriveFeedbackGuard drive_feedback_guard_;
  bool use_drive_feedback_guard_ = false;
  bool startup_waiting_for_feedback_ = false;
  std::chrono::steady_clock::time_point target_received_{};
  std::atomic<bool> startup_hold_active_{false};
  std::atomic<bool> startup_home_failed_{false};
  std::mutex collection_mutex_;
  std::vector<double> collection_target_;
  std::chrono::steady_clock::time_point collection_time_{};
  bool collection_active_ = false;
  bool collection_fault_ = false;
  bool collection_initialized_ = false;
  double collection_gripper_ = 0.0;
  std::atomic<int> collection_mode_{0};

  static constexpr size_t ARM_DOF = 7;
  static constexpr double GRIPPER_OPEN_M = 0.044;
  std::chrono::steady_clock::time_point last_control_time_;
  std::chrono::steady_clock::time_point interp_t0_;
  bool command_initialized_ = false;

  mutable std::mutex state_mutex_;
  JointStateSnapshot latest_state_;
  bool latest_state_valid_ = false;

  // ── Logging rate limiter ────────────────────────────────────────────────
  uint64_t recv_count_ = 0;
  std::chrono::steady_clock::time_point last_log_time_;
  int64_t log_interval_ms_ = 2000;

  // Per-side soft limits [rad], derived from openarm_description joint_limits.yaml
  // using the same offset/reflect rules as the xacro openarm-limits macro.
  std::array<double, ARM_DOF> pos_min_;
  std::array<double, ARM_DOF> pos_max_;
};

}  // namespace openarm_gravity_pd_control
