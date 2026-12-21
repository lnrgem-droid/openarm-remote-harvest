// Copyright 2025 OpenArm Contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0

#include "openarm_gravity_pd_control/arm_controller.hpp"
#include "openarm_gravity_pd_control/collection_tracking_guard.hpp"
#include "openarm_gravity_pd_control/tracking_assist.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <stdexcept>
#include <thread>

#include <openarm/damiao_motor/dm_motor_constants.hpp>
#include <yaml-cpp/yaml.h>

namespace openarm_gravity_pd_control {

// ── Motor hardware configuration ──────────────────────────────────────────────
// Mirrors DEFAULT_MOTOR_CONFIG in openarm_constants.hpp (openarm_teleop)
static const std::vector<openarm::damiao_motor::MotorType> ARM_MOTOR_TYPES = {
  openarm::damiao_motor::MotorType::DM8009,  // J1
  openarm::damiao_motor::MotorType::DM8009,  // J2
  openarm::damiao_motor::MotorType::DM4340,  // J3
  openarm::damiao_motor::MotorType::DM4340,  // J4
  openarm::damiao_motor::MotorType::DM4310,  // J5
  openarm::damiao_motor::MotorType::DM4310,  // J6
  openarm::damiao_motor::MotorType::DM4310,  // J7
};

static const std::vector<uint32_t> ARM_SEND_IDS = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07};
static const std::vector<uint32_t> ARM_RECV_IDS = {0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17};

static constexpr auto  GRIPPER_TYPE     = openarm::damiao_motor::MotorType::DM4310;
static constexpr uint32_t GRIPPER_SEND_ID = 0x08;
static constexpr uint32_t GRIPPER_RECV_ID = 0x18;

// Motor convention (matches openarm_hardware v10_simple_hardware):
//   closed = 0.0 rad,  open = gripper_max_rad (negative, e.g. -1.0472 rad = -60 deg)
static constexpr double GRIPPER_CLOSED_RAD = 0.0;

namespace {

// Bimanual joint-limit offsets applied by openarm_description xacro
// (urdf/arm/openarm_arm.xacro). Kept here so the runtime window matches the
// URDF/MoveIt window without re-deriving it from xacro at launch.
constexpr double kPi = 3.14159265358979323846;
constexpr double kJ1OffsetLeft  = -2.094396;        // -120 deg
constexpr double kJ2OffsetLeft  = -kPi / 2.0;       // -90 deg
constexpr double kJ2OffsetRight =  kPi / 2.0;       // +90 deg

// reflect[i] and offset[i] for joint i (1-based in yaml, 0-based here).
// Only J1 (offset) and J2 (reflect+offset) differ between left and right.
struct SideTransform {
  std::array<double, 7> reflect;
  std::array<double, 7> offset;
};

SideTransform sideTransform(ArmSide side)
{
  const bool is_left = (side == ArmSide::kLeft);
  const double reflect_j2 = is_left ? -1.0 : 1.0;
  const double j1_offset = is_left ? kJ1OffsetLeft : 0.0;
  const double j2_offset = is_left ? kJ2OffsetLeft : kJ2OffsetRight;
  return SideTransform{
    {1.0, reflect_j2, 1.0, 1.0, 1.0, 1.0, 1.0},
    {j1_offset, j2_offset, 0.0, 0.0, 0.0, 0.0, 0.0}};
}

// Loads joint1..joint7 `limit.{lower,upper}` from openarm_description yaml and
// applies the same reflect/offset as the xacro openarm-limits macro, returning
// the per-side [min, max] window for this arm.
std::pair<std::array<double, 7>, std::array<double, 7>>
loadJointLimits(const std::string & yaml_path, ArmSide side)
{
  if (yaml_path.empty()) {
    throw std::runtime_error("joint_limits_path is empty; cannot load joint limits");
  }
  const YAML::Node root = YAML::LoadFile(yaml_path);
  if (!root) {
    throw std::runtime_error("Failed to parse joint limits yaml: " + yaml_path);
  }

  const SideTransform tf = sideTransform(side);
  std::array<double, 7> lo{};
  std::array<double, 7> hi{};

  for (size_t i = 0; i < 7; ++i) {
    const std::string name = "joint" + std::to_string(i + 1);
    const YAML::Node jn = root[name];
    if (!jn || !jn["limit"]) {
      throw std::runtime_error("joint_limits yaml missing " + name + ".limit");
    }
    const YAML::Node lim = jn["limit"];
    const double base_lo = lim["lower"].as<double>();
    const double base_hi = lim["upper"].as<double>();

    // raw = base * reflect + offset; swap if the transform inverts the window.
    const double raw_lo = base_lo * tf.reflect[i] + tf.offset[i];
    const double raw_hi = base_hi * tf.reflect[i] + tf.offset[i];
    lo[i] = std::min(raw_lo, raw_hi);
    hi[i] = std::max(raw_lo, raw_hi);
  }
  return {lo, hi};
}

}  // namespace

// ── Constructor / Destructor ──────────────────────────────────────────────────
ArmController::ArmController(const std::string & can_interface,
                             const std::string & urdf_path,
                             const std::string & root_link,
                             const std::string & tip_link,
                             ArmSide side,
                             const std::string & joint_limits_path,
                             const ArmControlParams & params,
                             rclcpp::Logger logger)
: can_interface_(can_interface), params_(params),
  logger_(logger.get_child(can_interface))
{
  validateVelocityFeedbackScale(params_.velocity_feedback_scale, "velocity_feedback_scale");
  // 2026-12-21 (Claude): the J7 wire table and its velocity scale must change together.
  if (params_.j7_dm4340 != (std::abs(params_.velocity_feedback_scale[6] - 2.5) < 1e-9)) {
    throw std::invalid_argument("[" + can_interface +
      "] j7_dm4340 and velocity_feedback_scale[6] == 2.5 must be set together");
  }
  dynamics_ = std::make_unique<ArmDynamics>(urdf_path, root_link, tip_link);
  target_positions_.resize(ARM_DOF, 0.0);
  interp_from_.resize(ARM_DOF, 0.0);
  interp_to_.resize(ARM_DOF, 0.0);
  force_feedback_target_.assign(ARM_DOF, 0.0);
  force_feedback_filtered_.assign(ARM_DOF, 0.0);
  log_interval_ms_ = static_cast<int64_t>(params_.log_interval_s * 1000.0);
  if (params_.log_interval_s <= 0.0) {
    log_interval_ms_ = 0;
  }

  auto limits = loadJointLimits(joint_limits_path, side);
  pos_min_ = limits.first;
  pos_max_ = limits.second;
  // Both ArmController objects are constructed before either arm is enabled.
  // Fail here, not from a homing thread after its peer has started moving.
  use_drive_feedback_guard_ = params_.startup_home || params_.tracking_assist_enabled || params_.startup_tracking_assist_enabled || params_.gripper_contact_feedback;
  if (use_drive_feedback_guard_) drive_feedback_guard_.open(can_interface_);
}

ArmController::~ArmController()
{
  if (initialized_) {
    disable();
  }
  delete openarm_;
}

// ── Initialization ────────────────────────────────────────────────────────────
bool ArmController::init(const std::function<bool()> & keep_running)
{
  if (!keep_running()) return false;
  if (!dynamics_->init()) {
    std::cerr << "[ArmController][" << can_interface_ << "] Dynamics init failed." << std::endl;
    return false;
  }

  std::cout << "[ArmController][" << can_interface_ << "] Initializing motors..." << std::endl;


  openarm_ = new openarm::can::socket::OpenArm(can_interface_, /*enable_fd=*/true);
  auto arm_motor_types = ARM_MOTOR_TYPES;
  if (params_.j7_dm4340) arm_motor_types[6] = openarm::damiao_motor::MotorType::DM4340;
  std::cout << "[ArmController][" << can_interface_ << "] J7 wire table: "
            << (params_.j7_dm4340 ? "DM4340 (J7 = DM-J4340-2EC)" : "DM4310") << std::endl;
  openarm_->init_arm_motors(arm_motor_types, ARM_SEND_IDS, ARM_RECV_IDS);
  openarm_->init_gripper_motor(GRIPPER_TYPE, GRIPPER_SEND_ID, GRIPPER_RECV_ID);
  openarm_->set_callback_mode_all(openarm::damiao_motor::CallbackMode::STATE);
  if (!keep_running()) return false;
  if (params_.j7_dm4340) {
    // 2026-12-21 (Claude): read the disabled J7 before enabling anything. A J7
    // reading beyond its travel means the zero is missing or wrong; homing from
    // there would spin the wrist, so refuse to start this arm.
    for (int attempt = 0; attempt < 2; ++attempt) {
      openarm_->refresh_all();
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
      openarm_->recv_all();
    }
    const double q7 = openarm_->get_arm().get_motors().at(6).get_position();
    constexpr double kJ7StartMarginRad = 0.10;
    std::cout << "[ArmController][" << can_interface_ << "] J7 disabled reading: "
              << q7 << " rad" << std::endl;
    if (!std::isfinite(q7) || q7 < pos_min_[6] - kJ7StartMarginRad ||
        q7 > pos_max_[6] + kJ7StartMarginRad) {
      throw std::runtime_error("[" + can_interface_ + "] J7 reads " + std::to_string(q7) +
        " rad, outside its travel; J7 zero missing or wrong. Arm NOT enabled.");
    }
  }
  openarm_->enable_all();

  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  if (!keep_running()) return false;
  openarm_->refresh_all();
  openarm_->recv_all();
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  if (!keep_running()) return false;

  initialized_ = true;
  // Remote mode must never move merely because the process started.  The first
  // control step seeds command_positions_ from this measured pose; until an
  // explicit command arrives the arm therefore holds where it was enabled.
  const auto & arm_motors = openarm_->get_arm().get_motors();
  target_positions_.assign(ARM_DOF, 0.0);
  for (size_t i = 0; i < std::min(arm_motors.size(), ARM_DOF); ++i) {
    target_positions_[i] = arm_motors[i].get_position();
  }
  const auto & gripper_motors = openarm_->get_gripper().get_motors();
  if (!gripper_motors.empty() && params_.gripper_max_rad != 0.0) {
    target_gripper_ = std::clamp(
      gripper_motors[0].get_position() / params_.gripper_max_rad, 0.0, 1.0);
  }
  new_target_pending_ = true;

  // This is deliberately not a motor "set zero" operation.  It reproduces
  // the upstream controlled homing behaviour by travelling to the already
  // calibrated encoder q=0 pose, while retaining the current gripper opening.
  // It is opt-in because it causes physical motion during startup.
  if (params_.startup_home) {
    homeToZeroInterpolated(
      params_.startup_home_duration_s,
      params_.startup_home_timeout_s,
      params_.startup_home_tolerance_rad, keep_running);
    if (!keep_running()) return false;
    // Homing finishes before the remote watchdog can acknowledge ALIGN/RUN.
    // Keep the exact home target under the same startup gains across that
    // distributed handshake; the launcher explicitly releases this hold only
    // after RUNNING is confirmed.
    startup_hold_active_.store(true);
  }

  std::cout << "[ArmController][" << can_interface_ << "] Ready." << std::endl;
  return true;
}

bool ArmController::getJointStateSnapshot(JointStateSnapshot & snapshot) const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!latest_state_valid_) {
    return false;
  }
  snapshot = latest_state_;
  return true;
}

// ── Topic callback (any thread) ───────────────────────────────────────────────
void ArmController::setTargetJointState(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  if (msg->position.size() < ARM_DOF) {
    return;
  }
  std::lock_guard<std::mutex> lock(target_mutex_);

  auto now = std::chrono::steady_clock::now();
  if (!std::all_of(msg->position.begin(), msg->position.end(), [](double x) {return std::isfinite(x);})) return;
  const auto stamp_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
  auto tag = msg->header.frame_id;
  if (tag.compare(0,8,"act-run/") == 0) {
    const auto split = tag.rfind('/');
    if (tag.substr(split+1) != std::to_string(jog_epoch_)) return;
    tag.resize(split);
  }
  if (!jog_.accept(tag, stamp_ns, use_drive_feedback_guard_ &&
      !startup_hold_active_.load() && !startup_home_failed_.load())) return;
  target_received_ = now;
  recv_count_++;

  // log_interval_s <= 0：默认不打印，避免周期性 INFO 挤占控制线程。
  if (log_interval_ms_ > 0) {
    bool should_log = (recv_count_ == 1) ||
      (std::chrono::duration_cast<std::chrono::milliseconds>(
         now - last_log_time_).count() >= log_interval_ms_);
    if (should_log) {
      last_log_time_ = now;
      char buf[256];
      int off = 0;
      for (size_t i = 0; i < ARM_DOF && i < msg->position.size(); ++i) {
        off += std::snprintf(buf + off, sizeof(buf) - off, "%s%.3f",
                             (i > 0 ? ", " : ""), msg->position[i]);
      }
      double grip = (msg->position.size() > ARM_DOF) ? msg->position[ARM_DOF] : -1.0;
      RCLCPP_INFO(logger_, "Recv #%llu | J:[%s] G:%.3f",
        (unsigned long long)recv_count_, buf, grip);
    }
  }

  // robot_bridge sends the latest arm_pd command as a 500 Hz heartbeat. Treating
  // each identical heartbeat as a new waypoint would continually restart the
  // 20 ms interpolation segment, preventing the target from being reached.
  constexpr double kTargetChangeEpsilon = 1e-6;
  bool target_changed = target_positions_.size() != ARM_DOF;
  for (size_t i = 0; i < ARM_DOF; ++i) {
    target_changed = target_changed ||
      std::abs(target_positions_[i] - msg->position[i]) > kTargetChangeEpsilon;
  }
  for (size_t i = 0; i < ARM_DOF; ++i) {
    target_positions_[i] = msg->position[i];
  }
  if (msg->position.size() > ARM_DOF) {
    target_gripper_ = std::clamp(msg->position[ARM_DOF], 0.0, 1.0);
  }
  new_target_pending_ = new_target_pending_ || target_changed;
}

void ArmController::setForceFeedback(const std::vector<double> & torque,
                                    const std::vector<double> & remote_gripper)
{
  if (torque.size() < ARM_DOF) {
    return;
  }
  std::lock_guard<std::mutex> lock(force_feedback_mutex_);
  remote_gripper_valid_ = remote_gripper.size()==1 && std::isfinite(remote_gripper[0]) &&
    remote_gripper[0]>=params_.gripper_max_rad && remote_gripper[0]<=0.;
  if (remote_gripper_valid_) remote_gripper_q_=remote_gripper[0];
  for (size_t i = 0; i < ARM_DOF; ++i) {
    force_feedback_target_[i] = std::isfinite(torque[i]) ? torque[i] : 0.0;
  }
  if (torque.size() > ARM_DOF) {
    gripper_force_feedback_target_ = std::isfinite(torque[ARM_DOF]) ? torque[ARM_DOF] : 0.0;
  }
  force_feedback_time_ = std::chrono::steady_clock::now();
}

void ArmController::setCollectionTarget(const std::vector<double> & target)
{
  std::lock_guard<std::mutex> lock(collection_mutex_);
  {
    std::lock_guard<std::mutex> guard(target_mutex_);
    if (jog_.owned) return;
  }
  if (target.empty()) {
    collection_active_ = false;
    collection_fault_ = false;
    return;
  }
  if (startup_hold_active_.load() || target.size() != 8 ||
      !std::all_of(target.begin(), target.end(), [](double v) {return std::isfinite(v);})) return;
  for (size_t i = 0; i < ARM_DOF; ++i) {
    if (target[i] < pos_min_[i] || target[i] > pos_max_[i]) return;
  }
  if (target[7] < params_.gripper_max_rad || target[7] > 0.0) return;
  // Timeout is latched: refreshing the same stream cannot resume motion.
  if (collection_fault_) return;
  collection_target_ = target;
  collection_active_ = true;
  collection_time_ = std::chrono::steady_clock::now();
}

// ── Control step ──────────────────────────────────────────────────────────────
void ArmController::controlStep()
{
  if (startup_waiting_for_feedback_) {
    feedbackOnlyStep();
  } else if (startup_hold_active_.load()) {
    executeControlStep(&params_.startup_home_target);
  } else {
    executeControlStep(nullptr);
  }
}

void ArmController::feedbackOnlyStep()
{
  if (!initialized_) return;
  openarm_->refresh_all();
  openarm_->recv_all();
  const auto & motors = openarm_->get_arm().get_motors();
  JointStateSnapshot snapshot;
  for (size_t i = 0; i < std::min(motors.size(), ARM_DOF); ++i) {
    snapshot.position.push_back(motors[i].get_position());
    snapshot.velocity.push_back(calibratedFeedbackVelocity(
      motors[i].get_velocity(), params_.velocity_feedback_scale, i));
    snapshot.effort.push_back(motors[i].get_torque());
  }
  const auto & gripper = openarm_->get_gripper().get_motors();
  if (!gripper.empty() && params_.gripper_max_rad != 0.0) {
    snapshot.gripper_position = std::clamp(
      GRIPPER_OPEN_M * gripper[0].get_position() / params_.gripper_max_rad,
      0.0, GRIPPER_OPEN_M);
    snapshot.gripper_effort = gripper[0].get_torque();
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  latest_state_ = std::move(snapshot);
  latest_state_valid_ = true;
}

void ArmController::executeControlStep(const std::vector<double> * direct_target)
{
  if (!initialized_) {
    return;
  }

  openarm_->refresh_all();
  openarm_->recv_all();

  const auto & arm_motors = openarm_->get_arm().get_motors();
  const size_t n = std::min(arm_motors.size(), ARM_DOF);

  std::vector<double> q_act(n), dq_act(n), tau_act(n);
  for (size_t i = 0; i < n; ++i) {
    q_act[i]  = arm_motors[i].get_position();
    dq_act[i] = calibratedFeedbackVelocity(
      arm_motors[i].get_velocity(), params_.velocity_feedback_scale, i);
    tau_act[i] = arm_motors[i].get_torque();
  }

  double gripper_position = 0.0;
  double gripper_effort = 0.0;
  const auto & gripper_motors = openarm_->get_gripper().get_motors();
  if (!gripper_motors.empty() && params_.gripper_max_rad != 0.0) {
    gripper_position = std::clamp(
      GRIPPER_OPEN_M * gripper_motors[0].get_position() / params_.gripper_max_rad,
      0.0,
      GRIPPER_OPEN_M);
    gripper_effort = gripper_motors[0].get_torque();
  }

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    latest_state_.position = q_act;
    latest_state_.velocity = dq_act;
    latest_state_.effort = tau_act;
    latest_state_.gripper_position = gripper_position;
    latest_state_.gripper_effort = gripper_effort;
    latest_state_valid_ = true;
  }

  const auto now = std::chrono::steady_clock::now();
  const bool drive_feedback_ok = !use_drive_feedback_guard_ || drive_feedback_guard_.poll();
  std::vector<double> collection_pose;
  double collection_grip_target = 0.0;
  bool collection_servo = false;
  bool collection_faulted = false;
  {
    std::lock_guard<std::mutex> lock(collection_mutex_);
    if (collection_active_ && !direct_target) {
      collection_servo = true;
      if (!collection_initialized_) {
        command_positions_ = q_act;
        collection_gripper_ = gripper_position / GRIPPER_OPEN_M * params_.gripper_max_rad;
        collection_initialized_ = true;
      }
      const bool failed = collectionTrackingFailed(
        collection_target_, q_act,
        gripper_position / GRIPPER_OPEN_M * params_.gripper_max_rad,
        // The callback can refresh collection_time_ after the cycle's `now`
        // was sampled. The timestamp overload samples the clock here while
        // collection_mutex_ is held, so a fresh command cannot have negative age.
        collection_time_);
      if (failed && !collection_fault_) {
        collection_fault_ = true;
        collection_target_ = q_act;
        collection_target_.push_back(gripper_position / GRIPPER_OPEN_M * params_.gripper_max_rad);
        collection_gripper_ = collection_target_[7];
        command_positions_ = q_act;
        RCLCPP_ERROR(logger_, "Collection return stopped: timeout or tracking error; hold latched");
      }
      collection_pose.assign(collection_target_.begin(), collection_target_.begin()+ARM_DOF);
      collection_grip_target = collection_target_[7];
      direct_target = &collection_pose;
      collection_mode_.store(collection_fault_ ? 2 : 1);
      collection_faulted = collection_fault_;
    } else {
      collection_initialized_ = false;
      collection_mode_.store(0);
    }
  }
  const auto jog_now = std::chrono::steady_clock::now();
  const auto jog_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(jog_now.time_since_epoch()).count();
  const auto oldest_drive = drive_feedback_guard_.oldestEnabledNs(jog_now);
  const bool jog_feedback = oldest_drive > 0 && jog_ns-oldest_drive <= 33333333 && use_drive_feedback_guard_ && drive_feedback_ok &&
    drive_feedback_guard_.enabledFeedbackMask(jog_now) == 0xff && n == ARM_DOF &&
    !startup_hold_active_.load() && !startup_home_failed_.load() && !direct_target &&
    !gripper_motors.empty() && params_.gripper_max_rad != 0.0 && std::isfinite(gripper_position) && std::isfinite(gripper_effort) &&
    std::all_of(dq_act.begin(), dq_act.end(), [](double v) {return std::isfinite(v);}) &&
    std::all_of(tau_act.begin(), tau_act.end(), [](double v) {return std::isfinite(v);}) &&
    std::all_of(q_act.begin(), q_act.end(), [](double q) {return std::isfinite(q);});
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    latest_state_.jog_sample_ns = jog_feedback ? oldest_drive : 0;
  }
  bool act_override = false;
  {
    std::lock_guard<std::mutex> lock(target_mutex_);
    act_override = jog_.owned;
    if (jog_.owned && jog_.rebase && jog_feedback && !jog_.hold) {
      command_positions_ = interp_from_ = interp_to_ = q_act;
      new_target_pending_ = true;
      jog_.rebase = false;
    }
    jog_.tick(jog_ns, jog_feedback);
    if (jog_.owned && !jog_feedback) jog_reacquire_ = true;
    const bool feedback_recovered = jog_reacquire_ && jog_feedback && jog_.hold;
    if (feedback_recovered) {
      jog_.latched = false;
      jog_reacquire_ = false;
    }
    if (jog_.owned && jog_.hold && !jog_.latched && command_initialized_) {
      // On CAN loss keep the last bounded setpoint. Never chase missing feedback.
      if (jog_feedback && jog_.holdArmAtFeedback(feedback_recovered)) {
        command_positions_ = q_act;
      }
      if (jog_.permit && last_gripper_command_ >= 0.0)
        target_gripper_ = last_gripper_command_;
      interp_from_ = interp_to_ = target_positions_ = command_positions_;
      new_target_pending_ = false;
      jog_.latched = true;
    }
  }
  {
    std::lock_guard<std::mutex> target_lock(target_mutex_);
    std::lock_guard<std::mutex> state_lock(state_mutex_);
    latest_state_.jog_epoch = jog_epoch_;
    latest_state_.jog_mode = !jog_.owned ? 0 : (jog_.hold && jog_.latched ? 2 : 1);
  }
  double dt = params_.control_dt;
  if (command_initialized_) {
    dt = std::clamp(
      std::chrono::duration<double>(now - last_control_time_).count(), 0.0, 0.01);
  }
  last_control_time_ = now;

  if (!command_initialized_ || command_positions_.size() != n) {
    command_positions_ = q_act;
    interp_from_ = q_act;
    interp_to_ = q_act;
    command_initialized_ = true;
  }

  std::vector<double> q_des(n);
  double gripper_target = 0.0;
  if (direct_target) {
    q_des = *direct_target;
    std::lock_guard<std::mutex> lock(target_mutex_);
    gripper_target = target_gripper_;
  } else {
    {
      std::lock_guard<std::mutex> lock(target_mutex_);
      if (new_target_pending_) {
        interp_from_ = command_positions_;
        interp_to_ = target_positions_;
        applyPositionLimits(interp_to_);
        interp_t0_ = now;
        new_target_pending_ = false;
      }
      gripper_target = target_gripper_;
    }

    // Sample linear segment between consecutive joint_command waypoints.
    double alpha = 1.0;
    if (params_.command_interp_s > 0.0) {
      alpha = std::clamp(
        std::chrono::duration<double>(now - interp_t0_).count() / params_.command_interp_s,
        0.0, 1.0);
    }
    for (size_t i = 0; i < n; ++i) {
      q_des[i] = (1.0 - alpha) * interp_from_[i] + alpha * interp_to_[i];
    }
  }

  if (collection_servo) {
    collection_gripper_ += std::clamp(collection_grip_target-collection_gripper_, -0.25*dt, 0.25*dt);
    gripper_target = collection_gripper_ / params_.gripper_max_rad;
  }

  for (size_t i = 0; i < n; ++i) {
    command_positions_[i] = rateLimitedPosition(command_positions_[i], q_des[i],
      collection_servo ? kCollectionReturnMaxVelocity : params_.max_joint_vel[i], dt);
  }

  std::vector<double> tau_grav(n, 0.0);
  dynamics_->computeGravity(q_act, tau_grav);
  for (auto & t : tau_grav) {
    t *= params_.grav_scale;
  }

  // Haptic feedback is deliberately additive to gravity compensation, not a
  // replacement for it.  The remote gateway supplies the opposite of the
  // follower contact torque; apply a low-pass filter, hard per-joint clamp,
  // and stale-message decay before it can reach the leader motors.
  std::vector<double> tau_haptic(n, 0.0);
  {
    std::lock_guard<std::mutex> lock(force_feedback_mutex_);
    const bool fresh = params_.force_feedback_enabled &&
      force_feedback_time_.time_since_epoch().count() != 0 &&
      std::chrono::duration<double>(now - force_feedback_time_).count() <=
        params_.force_feedback_timeout_s;
    const double alpha = std::clamp(params_.force_feedback_filter_alpha, 0.0, 1.0);
    for (size_t i = 0; i < n; ++i) {
      const double raw = fresh ? params_.force_feedback_scale * force_feedback_target_[i] : 0.0;
      const double limit = i < params_.force_feedback_max_torque.size() ?
        std::abs(params_.force_feedback_max_torque[i]) : 0.0;
      const double bounded = std::clamp(raw, -limit, limit);
      force_feedback_filtered_[i] += alpha * (bounded - force_feedback_filtered_[i]);
      tau_haptic[i] = force_feedback_filtered_[i];
      if (collection_servo || act_override) tau_haptic[i] = 0.0;
    }
  }

  std::vector<openarm::damiao_motor::MITParam> arm_cmds;
  arm_cmds.reserve(n);
  std::vector<double> interaction_effort(n, 0.0);
  bool command_fresh = false;
  {
    std::lock_guard<std::mutex> lock(target_mutex_);
    command_fresh = target_received_.time_since_epoch().count() != 0 &&
      now-target_received_ < std::chrono::milliseconds(100);
  }
  // Saved-pose return uses the same bounded correction as startup, only while
  // its servo is healthy. Normal leader FOLLOW remains gravity/haptics only.
  // A latched return fault must never retain this extra restoring torque.
  const bool assist_permitted = !act_override && drive_feedback_ok && !startup_home_failed_.load() &&
    (collection_servo ? collectionReturnAssistAllowed(drive_feedback_ok,
       collection_faulted, params_.startup_tracking_assist_enabled) :
     (direct_target ? params_.startup_tracking_assist_enabled :
      (params_.tracking_assist_enabled && command_fresh && !params_.bilateral_position_feedback_enabled)));
  for (size_t i = 0; i < n; ++i) {
    const auto & active_kp = direct_target ? params_.startup_home_kp :
      (params_.bilateral_position_feedback_enabled ? params_.bilateral_kp : params_.kp);
    const auto & active_kd = direct_target ? params_.startup_home_kd :
      (params_.bilateral_position_feedback_enabled ? params_.bilateral_kd : params_.kd);
    const double kp = (i < active_kp.size()) ? active_kp[i] : 10.0;
    const double kd = (i < active_kd.size()) ? active_kd[i] : 0.5;
    const double assist = trackingAssist(command_positions_[i]-q_act[i], dq_act[i],
      params_.tracking_assist_kp[i], params_.tracking_assist_kd[i],
      params_.tracking_assist_limit[i], assist_permitted);
    const double commanded_torque =
      kp * (command_positions_[i] - q_act[i]) + kd * (-dq_act[i]) + tau_grav[i] + tau_haptic[i] + assist;
    // The motor reports its measured actuator torque.  Removing our own
    // gravity/PD command gives the best available contact-torque estimate in
    // this hardware configuration (no dedicated joint torque sensor).
    interaction_effort[i] = tau_act[i] - commanded_torque;
    arm_cmds.push_back({kp, kd, command_positions_[i], 0.0, tau_grav[i] + tau_haptic[i] + assist});
  }

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    latest_state_.effort = interaction_effort;
  }

  openarm_->get_arm().mit_control_all(arm_cmds);

  if (!openarm_->get_gripper().get_motors().empty()) {
    const double gripper_rad =
      GRIPPER_CLOSED_RAD + gripper_target * (params_.gripper_max_rad - GRIPPER_CLOSED_RAD);
    double gripper_haptic = 0.0;
    {
      std::lock_guard<std::mutex> lock(force_feedback_mutex_);
      const bool fresh = params_.force_feedback_enabled &&
        force_feedback_time_.time_since_epoch().count() != 0 &&
        std::chrono::duration<double>(now - force_feedback_time_).count() <=
          params_.force_feedback_timeout_s;
      const double raw = fresh ? params_.force_feedback_scale * gripper_force_feedback_target_ : 0.0;
      const double bounded = std::clamp(raw, -0.20, 0.20);
      const double alpha = std::clamp(params_.force_feedback_filter_alpha, 0.0, 1.0);
      gripper_force_feedback_filtered_ += alpha * (bounded - gripper_force_feedback_filtered_);
      gripper_haptic = gripper_force_feedback_filtered_;
      if (params_.gripper_contact_feedback) {
        const auto& motor=openarm_->get_gripper().get_motors()[0];
        gripper_haptic=gripper_contact_.step(motor.get_position(),
          calibratedFeedbackVelocity(motor.get_velocity(), params_.velocity_feedback_scale, ARM_DOF),
          remote_gripper_q_, params_.gripper_max_rad, dt,
          fresh && remote_gripper_valid_ && !direct_target && !collection_servo &&
          drive_feedback_guard_.gripperHealthy(std::chrono::steady_clock::now()));
      }
    }
    if (collection_servo || act_override) gripper_haptic = 0.0;
    const double gripper_kp = collection_servo ? 3.0 : (params_.bilateral_position_feedback_enabled ?
      params_.bilateral_gripper_kp : params_.gripper_kp);
    const double gripper_kd = collection_servo ? 0.15 : (params_.bilateral_position_feedback_enabled ?
      params_.bilateral_gripper_kd : params_.gripper_kd);
    openarm_->get_gripper().mit_control_all(
      {{gripper_kp, gripper_kd, gripper_rad, 0.0, gripper_haptic}});
    last_gripper_command_ = gripper_target;
  }

  openarm_->recv_all();
}

void ArmController::disable()
{
  // Stop the control loop from issuing further commands first.
  initialized_ = false;

  if (openarm_) {
    // A single disable frame per motor is occasionally dropped on the CAN bus,
    // leaving some motors still enabled/holding torque. Resend several times
    // with a short gap so every motor reliably receives the disable command.
    for (int attempt = 0; attempt < 5; ++attempt) {
      openarm_->disable_all();
      openarm_->recv_all();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }
}

void ArmController::applyPositionLimits(std::vector<double> & positions) const
{
  for (size_t i = 0; i < std::min(positions.size(), ARM_DOF); ++i) {
    positions[i] = std::clamp(positions[i], pos_min_[i], pos_max_[i]);
  }
}

void ArmController::homeToZeroInterpolated(
  double duration_s, double timeout_s, double tolerance_rad,
  const std::function<bool()> & keep_running)
{
  if (!keep_running()) return;
  // Verify enabled feedback after the enable command, before sending any
  // homing target. A missed reply only causes a read-only refresh retry.
  const auto feedback_deadline = DriveFeedbackGuard::Clock::now() + std::chrono::milliseconds(450);
  unsigned enabled_mask = 0;
  do {
    if (!keep_running()) return;
    openarm_->refresh_all();
    openarm_->recv_all();
    drive_feedback_guard_.poll();
    enabled_mask = drive_feedback_guard_.enabledFeedbackMask(DriveFeedbackGuard::Clock::now());
    if (enabled_mask == 0xff) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  } while (DriveFeedbackGuard::Clock::now() < feedback_deadline);
  if (enabled_mask != 0xff) {
    RCLCPP_ERROR(logger_,
      "Startup homing feedback unavailable: before motion, missing_enabled_mask=0x%02x",
      0xffu ^ enabled_mask);
    startup_waiting_for_feedback_ = true;
    startup_home_failed_.store(true);
    return;
  }

  const auto & arm_motors = openarm_->get_arm().get_motors();
  std::vector<double> start_q(ARM_DOF, 0.0);
  std::vector<double> home_target(ARM_DOF, 0.0);
  for (size_t i = 0; i < std::min(arm_motors.size(), ARM_DOF); ++i) {
    start_q[i] = arm_motors[i].get_position();
  }

  const auto & configured_home = params_.startup_home_target;
  RCLCPP_WARN(logger_,
    "Startup homing to upstream OpenArm INITIAL_POSITION over %.1f s (timeout %.1f s); motor zero offsets are unchanged.",
    duration_s, timeout_s);
  const auto t0 = std::chrono::steady_clock::now();
  auto last_verified = start_q;
  const auto hold_at_last_verified = [&]() {
    startup_home_failed_.store(true);
    home_target = last_verified;
    params_.startup_home_target = home_target;
    command_positions_ = home_target;
    interp_from_ = home_target;
    interp_to_ = home_target;
  };
  while (keep_running()) {
    // The guard retains only feedback younger than 50 ms. Abort this
    // trajectory if any drive stops reporting enabled, and preserve the last
    // pose that was checked before the interruption.
    drive_feedback_guard_.poll();
    enabled_mask = drive_feedback_guard_.enabledFeedbackMask(DriveFeedbackGuard::Clock::now());
    if (enabled_mask != 0xff) {
      RCLCPP_ERROR(logger_,
        "Startup homing feedback unavailable: during motion, missing_enabled_mask=0x%02x",
        0xffu ^ enabled_mask);
      hold_at_last_verified();
      break;
    }
    for (size_t i = 0; i < ARM_DOF; ++i) last_verified[i] = arm_motors[i].get_position();
    const double elapsed =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    const double alpha = std::min(elapsed / duration_s, 1.0);
    for (size_t i = 0; i < ARM_DOF; ++i) {
      home_target[i] = start_q[i] * (1.0 - alpha) + configured_home[i] * alpha;
    }
    applyPositionLimits(home_target);
    executeControlStep(&home_target);
    if (alpha >= 1.0) {
      const auto & current_motors = openarm_->get_arm().get_motors();
      double max_error = 0.0;
      size_t worst_joint = 0;
      for (size_t i = 0; i < std::min(current_motors.size(), ARM_DOF); ++i) {
        const double error=std::abs(current_motors[i].get_position()-configured_home[i]);
        if (error>max_error) {max_error=error; worst_joint=i;}
      }
      const bool feedback_ok =
        drive_feedback_guard_.enabledFeedbackMask(DriveFeedbackGuard::Clock::now()) == 0xff;
      if (max_error <= tolerance_rad && feedback_ok) {
        RCLCPP_WARN(logger_, "Startup homing reached upstream initial pose within %.3f rad.", tolerance_rad);
        break;
      }
      if (elapsed >= timeout_s) {
        RCLCPP_ERROR(logger_,
          "Startup homing timed out: J%zu target=%.4f actual=%.4f error=%.4f rad, feedback_enabled_fresh=%d; latching measured pose, correction off, restart required.",
          worst_joint+1, configured_home[worst_joint], current_motors[worst_joint].get_position(),
          max_error, feedback_ok);
        // Preserve the same hold and refuse startup release after a timeout.
        hold_at_last_verified();
        break;
      }
    }
    const auto sleep_ms = std::max(
      1, static_cast<int>(std::lround(params_.control_dt * 1000.0)));
    std::this_thread::sleep_for(std::chrono::milliseconds(sleep_ms));
  }
  std::lock_guard<std::mutex> lock(target_mutex_);
  target_positions_ = home_target;
  new_target_pending_ = true;
  RCLCPP_WARN(logger_, "Startup homing command complete.");
}

}  // namespace openarm_gravity_pd_control
