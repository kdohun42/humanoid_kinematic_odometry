#ifndef HUMANOID_KINEMATIC_ODOMETRY__SETUP_HPP_
#define HUMANOID_KINEMATIC_ODOMETRY__SETUP_HPP_

#include <rclcpp/rclcpp.hpp>
#include <dynamixel_hardware_msgs/msg/dynamixel_control_msgs.hpp>
#include <humanoid_interfaces/msg/tune2_ik_msg.hpp>
#include <humanoid_interfaces/msg/ik_end_msg.hpp>
#include "humanoid_kinematic_odometry/kinematics.hpp"
#include "humanoid_kinematic_odometry/odometry.hpp"
#include <array>
#include <chrono>
#include <cstddef>

class KinematicOdometry : public rclcpp::Node
{
public:
  KinematicOdometry();

private:

  Kinematics kinematics_;
  Odometry odometry_;


  void control_callback(const dynamixel_hardware_msgs::msg::DynamixelControlMsgs::ConstSharedPtr msg);
  void tune_callback(const humanoid_interfaces::msg::Tune2IkMsg::ConstSharedPtr msg);
  void ikend_callback(const humanoid_interfaces::msg::IkEndMsg::ConstSharedPtr msg);
  void measurement_timer_callback();
  void finish_measurement();

  // 실험마다 시작 Pose와 시각만 저장한다. FK/오도메트리 누적은 계속 동작한다.
  using MeasurementClock = std::chrono::steady_clock;
  bool has_pose_ = false;
  bool walk_requested_ = false;
  bool measurement_active_ = false;
  bool measurement_end_received_ = false;
  bool measurement_invalid_ = false;
  bool measurement_command_changed_ = false;
  OdometryPose measurement_start_pose_{};
  MeasurementClock::time_point measurement_start_time_{};
  MeasurementClock::time_point measurement_stop_request_time_{};
  MeasurementClock::time_point measurement_end_time_{};
  std::array<double, 3> measurement_command_{};
  std::size_t measurement_frames_ = 0;
  std::size_t measurement_valid_deltas_ = 0;

  // 모터 id에 대응하는 관절
  struct MotorJointMapping
  {
    int motor_id; // 모터 id
    const char* joint_name; // 대응 관절
    int direction; // 회전 방향
  };

  // 모터 id, 대응 관절, 회전 방향 1이면 모터 값이 증가하는 방향이 +x, -1이면 모터 값이 증가하는 방향이 +x
  static constexpr std::array<MotorJointMapping, 13> motor_mapping = {{
    {10, "left_hip_roll_joint", 1},
    {11, "right_hip_roll_joint", 1},
    {12, "left_hip_yaw_joint", -1},
    {13, "right_hip_yaw_joint", 1},
    {14, "left_hip_pitch_joint", 1},
    {15, "right_hip_pitch_joint", -1},
    {16, "left_knee_pitch_joint", 1},
    {17, "right_knee_pitch_joint", -1},
    {18, "left_ankle_pitch_joint", -1},
    {19, "right_ankle_pitch_joint", 1},
    {20, "left_ankle_roll_joint", 1},
    {21, "right_ankle_roll_joint", 1},
    {22, "waist_yaw_joint", 1}
  }};

  std::array<double, 13> joint_angles_{};
  double Motor_angle2Urdf_angle(double motor_angle, int direction);

  rclcpp::Subscription<dynamixel_hardware_msgs::msg::DynamixelControlMsgs>::SharedPtr subscription_;
  rclcpp::Subscription<humanoid_interfaces::msg::Tune2IkMsg>::SharedPtr tune_subscription_;
  rclcpp::Subscription<humanoid_interfaces::msg::IkEndMsg>::SharedPtr ikend_subscription_;
  rclcpp::TimerBase::SharedPtr measurement_timer_;
};

#endif  // HUMANOID_KINEMATIC_ODOMETRY__KINEMATIC_ODOMETRY_HPP_
