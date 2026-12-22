#ifndef HUMANOID_KINEMATIC_ODOMETRY__SETUP_HPP_
#define HUMANOID_KINEMATIC_ODOMETRY__SETUP_HPP_

#include <rclcpp/rclcpp.hpp>
#include <dynamixel_hardware_msgs/msg/dynamixel_control_msgs.hpp>
#include "humanoid_kinematic_odometry/kinematics.hpp"
#include "humanoid_kinematic_odometry/odometry.hpp"
#include <array>

class KinematicOdometry : public rclcpp::Node
{
public:
  KinematicOdometry();

private:

  Kinematics kinematics_;
  Odometry odometry_;


  void control_callback(const dynamixel_hardware_msgs::msg::DynamixelControlMsgs::ConstSharedPtr msg);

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
    {22, "waist_yaw_joint", 0}
  }};

  std::array<double, 13> joint_angles_{};
  double Motor_angle2Urdf_angle(double motor_angle, int direction);

  rclcpp::Subscription<dynamixel_hardware_msgs::msg::DynamixelControlMsgs>::SharedPtr subscription_;
};

#endif  // HUMANOID_KINEMATIC_ODOMETRY__KINEMATIC_ODOMETRY_HPP_
