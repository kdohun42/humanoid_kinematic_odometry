#include "humanoid_kinematic_odometry/setup.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>

#include <functional>
#include <iomanip>
#include <memory>
#include <sstream>

KinematicOdometry::KinematicOdometry()
    : Node("kinematic_odometry")
{
    const auto urdf_path =
    ament_index_cpp::get_package_share_directory("humanoid_kinematic_odometry") + "/urdf/humanoid_upper_body_export.urdf";

    kinematics_.initialize(urdf_path);

    std::array<const char*, 13> joint_names{};

    for (std::size_t i = 0; i < motor_mapping.size(); ++i)
    {
        joint_names[i] = motor_mapping[i].joint_name;
    }

    kinematics_.initializeJointMapping(joint_names);

    /* =====================================================
    kinematics_.computeForwardKinematics();

    std::ostringstream neutral_pose;

    neutral_pose << "Neutral left sole [m]: "
             << kinematics_.getLeftFootPose().translation().transpose()

             << "\nNeutral right sole [m]: "
             << kinematics_.getRightFootPose().translation().transpose();

    const auto neutral_support = odometry_.detectSupportFoot(
        kinematics_.getLeftFootPose(),
        kinematics_.getRightFootPose());

    neutral_pose << "\nNeutral support: "
             << Odometry::supportFootName(neutral_support);

    RCLCPP_INFO(get_logger(), "%s", neutral_pose.str().c_str());
    */// =======================================================

    const auto& model = kinematics_.getModel();
    RCLCPP_INFO(get_logger(),"URDF loaded: %s, nq=%d, nv=%d", model.name.c_str(), model.nq, model.nv);

    subscription_ = create_subscription<
        dynamixel_hardware_msgs::msg::DynamixelControlMsgs>(
        "/dynamixel_control", rclcpp::QoS(10).best_effort(),
        std::bind(&KinematicOdometry::control_callback, this, std::placeholders::_1)
    );

    RCLCPP_INFO( get_logger(), "Waiting for /dynamixel_control");
}

// 모터 각도를 URDF 기준 관절각으로 변환
double KinematicOdometry::Motor_angle2Urdf_angle(double motor_angle, int direction)
{
    return motor_angle * direction;
}

// 모터 목표 각도 수신
void KinematicOdometry::control_callback(const dynamixel_hardware_msgs::msg::DynamixelControlMsgs::ConstSharedPtr msg)
{
    constexpr std::size_t motor_count = motor_mapping.size();

    if (msg->motor_control.size() != motor_count)
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Expected %zu motors, received %zu", motor_count, msg->motor_control.size());
        return;
    }

    std::ostringstream output;

    output << "Goal positions [rad]:" << std::fixed << std::setprecision(4);

    for (std::size_t i = 0; i < motor_count; ++i)
    {
        const auto& motor = motor_mapping[i];
        double motor_angle = msg->motor_control[i].goal_position;

        joint_angles_[i] = Motor_angle2Urdf_angle( motor_angle,motor.direction);

        output << "\nID " << motor.motor_id
               << " | " << motor.joint_name
               << " | Motor: " << motor_angle
               << " | URDF: " << joint_angles_[i]
               << " rad";
    }

    kinematics_.updateJointAngles(joint_angles_);

    kinematics_.computeForwardKinematics();


    const auto left_foot = kinematics_.getLeftFootPose();
    const auto right_foot = kinematics_.getRightFootPose();
    const auto support = odometry_.detectSupportFoot(left_foot, right_foot); // 지지발 판단
    const auto delta = odometry_.update(left_foot, right_foot, support);
    const auto pose = odometry_.getPose();

    /*
    output << "\nLeft sole [m]: "
           << left_foot.translation().transpose()

           << "\nRight sole [m]: "
           << right_foot.translation().transpose()

           << "\nLeft sole transform:\n"
           << left_foot.toHomogeneousMatrix()

           << "\nRight sole transform:\n"
           << right_foot.toHomogeneousMatrix()

           << "\nSupport foot: "
           << Odometry::supportFootName(support)

           << "\nHeight difference [m]: "
           << left_foot.translation().z() - right_foot.translation().z();


    output << "\nPinocchio q: " << kinematics_.getQ().transpose();
    */

    /*
    // 보행 주기에 맞춰서 지지발, 양발의 높이 차 출력
    RCLCPP_INFO_THROTTLE( get_logger(), *get_clock(), 10,
    "Support: %s | Height difference: %.2f mm",
    Odometry::supportFootName(support), (left_foot.translation().z() - right_foot.translation().z()) * 1000.0
    );
    */

    if (delta.valid)
    {
        RCLCPP_INFO(
        get_logger(),
        "Support: %s | Reference: %s | "
        "dx: %.3f mm | dy: %.3f mm | dtheta: %.5f rad",
        Odometry::supportFootName(support),
        Odometry::supportFootName(delta.reference),
        delta.dx * 1000.0,
        delta.dy * 1000.0,
        delta.dtheta
        );
    }

    RCLCPP_INFO_THROTTLE(
    get_logger(),
    *get_clock(),
    100,

    "Delta: x=%.3f mm, y=%.3f mm, yaw=%.5f rad | "
    "Pose: x=%.3f mm, y=%.3f mm, yaw=%.5f rad",

    delta.dx * 1000.0,
    delta.dy * 1000.0,
    delta.dtheta,

    pose.x * 1000.0,
    pose.y * 1000.0,
    pose.theta
    );
}


int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<KinematicOdometry>());
    rclcpp::shutdown();
    return 0;
}