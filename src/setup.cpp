#include "humanoid_kinematic_odometry/setup.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>

#include <functional>
#include <cmath>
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

    // tune_walk의 WALK/STOP 명령과 ik_walk의 종료 보행 완료 신호를 이용한다.
    // 측정 기능은 기존 오도메트리 계산이나 모터 제어에 영향을 주지 않는다.
    if (declare_parameter<bool>("measurement_enabled", true))
    {
        tune_subscription_ = create_subscription<humanoid_interfaces::msg::Tune2IkMsg>(
            "/tune2walk", rclcpp::QoS(10).reliable(),
            std::bind(&KinematicOdometry::tune_callback, this, std::placeholders::_1));

        ikend_subscription_ = create_subscription<humanoid_interfaces::msg::IkEndMsg>(
            "/ikend", rclcpp::QoS(10).reliable(),
            std::bind(&KinematicOdometry::ikend_callback, this, std::placeholders::_1));

        measurement_timer_ = create_wall_timer(
            std::chrono::milliseconds(20),
            std::bind(&KinematicOdometry::measurement_timer_callback, this));
        RCLCPP_INFO(get_logger(), "Measurement ready after first motor frame. Set test values, then press WALK and STOP.");
    }
}

void KinematicOdometry::tune_callback(
    const humanoid_interfaces::msg::Tune2IkMsg::ConstSharedPtr msg)
{
    const std::array<double, 3> command{msg->test_x, msg->test_side, msg->test_yaw};

    // WALK: false -> true (반복된 GUI 메시지에는 다시 시작하지 않음)
    if (msg->ik_flag && !walk_requested_)
    {
        if (measurement_active_)
        {
            RCLCPP_WARN(get_logger(), "MEASUREMENT EXCLUDED: WALK restarted before previous STOP completed.");
            measurement_active_ = false;
        }
        else if (!has_pose_)
        {
            RCLCPP_WARN(get_logger(), "MEASUREMENT SKIPPED: no initial /dynamixel_control frame. Start odometry before ik_walk.");
        }
        else if (!std::isfinite(command[0]) || !std::isfinite(command[1]) || !std::isfinite(command[2]))
        {
            RCLCPP_WARN(get_logger(), "MEASUREMENT SKIPPED: invalid walking command.");
        }
        else
        {
            measurement_start_pose_ = odometry_.getPose();
            measurement_start_time_ = MeasurementClock::now();
            measurement_command_ = command;
            measurement_frames_ = 0;
            measurement_valid_deltas_ = 0;
            measurement_end_received_ = false;
            measurement_invalid_ = false;
            measurement_command_changed_ = false;
            measurement_active_ = true;

            RCLCPP_INFO(get_logger(),
                "MEASUREMENT START | command X=%.3f, Y=%.3f, Yaw=%.3f",
                command[0], command[1], command[2]);
        }
    }
    else if (msg->ik_flag && measurement_active_ && command != measurement_command_)
    {
        // 한 행에는 고정된 보행 명령만 사용한다.
        if (!measurement_command_changed_)
        {
            RCLCPP_WARN(get_logger(), "MEASUREMENT: command changed during walking; exclude this trial.");
        }
        measurement_command_changed_ = true;
    }

    // STOP 명령은 종료 보행의 시작일 뿐이므로, /ikend=1까지 계속 누적한다.
    if (!msg->ik_flag && walk_requested_ && measurement_active_)
    {
        measurement_stop_request_time_ = MeasurementClock::now();
        RCLCPP_INFO(get_logger(), "MEASUREMENT STOP requested, waiting for /ikend=1.");
    }
    walk_requested_ = msg->ik_flag;
}

void KinematicOdometry::ikend_callback(
    const humanoid_interfaces::msg::IkEndMsg::ConstSharedPtr msg)
{
    if (msg->ikend != 1 || !measurement_active_ || walk_requested_ || measurement_end_received_)
    {
        return;
    }

    measurement_end_time_ = MeasurementClock::now();
    measurement_end_received_ = true;
}

void KinematicOdometry::measurement_timer_callback()
{
    if (!measurement_active_ || walk_requested_)
    {
        return;
    }

    const auto now = MeasurementClock::now();
    // 마지막 motor packet과 ikend는 다른 토픽이므로 수신 순서가 바뀔 수 있다.
    // 150ms 동안 마지막 패킷을 처리하되, 시간은 ikend 수신 시각까지만 계산한다.
    if (measurement_end_received_)
    {
        if (now - measurement_end_time_ >= std::chrono::milliseconds(150))
        {
            finish_measurement();
        }
    }
    else if (now - measurement_stop_request_time_ >= std::chrono::seconds(15))
    {
        RCLCPP_WARN(get_logger(), "MEASUREMENT EXCLUDED: /ikend=1 not received within 15 seconds of STOP.");
        measurement_active_ = false;
    }
}

void KinematicOdometry::finish_measurement()
{
    const auto relative = Odometry::relativePose(
        measurement_start_pose_, odometry_.getPose());
    const double duration = std::chrono::duration<double>(
        measurement_end_time_ - measurement_start_time_).count();
    const bool valid = !measurement_invalid_ && !measurement_command_changed_ &&
        measurement_valid_deltas_ > 0 && duration > 0.0 &&
        std::isfinite(relative.x) && std::isfinite(relative.y) && std::isfinite(relative.theta);

    RCLCPP_INFO(get_logger(),
        "MEASUREMENT RESULT [%s] | D(X)=%.3f E(Y)=%.3f F(Yaw)=%.3f | "
        "G(Time)=%.3f s | K(Odom X)=%.3f mm L(Odom Y)=%.3f mm M(Odom Yaw)=%.5f rad | "
        "frames=%zu valid_deltas=%zu",
        valid ? "USE" : "EXCLUDE",
        measurement_command_[0], measurement_command_[1], measurement_command_[2],
        duration, relative.x * 1000.0, relative.y * 1000.0, relative.theta,
        measurement_frames_, measurement_valid_deltas_);

    measurement_active_ = false;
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
        if (measurement_active_)
        {
            measurement_invalid_ = true;
        }
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Expected %zu motors, received %zu", motor_count, msg->motor_control.size());
        return;
    }

    std::ostringstream output;

    output << "Goal positions [rad]:" << std::fixed << std::setprecision(4);

    for (std::size_t i = 0; i < motor_count; ++i)
    {
        const auto& motor = motor_mapping[i];
        double motor_angle = msg->motor_control[i].goal_position;

        if (!std::isfinite(motor_angle))
        {
            if (measurement_active_)
            {
                measurement_invalid_ = true;
            }
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Non-finite motor angle received.");
            return;
        }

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

    if (support != SupportFoot::UNKNOWN &&
        std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.theta))
    {
        has_pose_ = true;
    }
    if (measurement_active_)
    {
        ++measurement_frames_;
        if (delta.valid && std::isfinite(delta.dx) && std::isfinite(delta.dy) &&
            std::isfinite(delta.dtheta))
        {
            ++measurement_valid_deltas_;
        }
        else if (support == SupportFoot::UNKNOWN ||
                 (delta.valid && (!std::isfinite(delta.dx) || !std::isfinite(delta.dy) ||
                                  !std::isfinite(delta.dtheta))))
        {
            measurement_invalid_ = true;
        }
    }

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
