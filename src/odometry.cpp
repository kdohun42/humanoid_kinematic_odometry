#include "humanoid_kinematic_odometry/odometry.hpp"
#include <cmath>

// 지지발 판단 함수
SupportFoot Odometry::detectSupportFoot(const pinocchio::SE3& left_foot, const pinocchio::SE3& right_foot) const
{   
    // 왼발, 오른발의 변환 행렬에서 z 좌표를 가져옴
    const double z_left = left_foot.translation().z();
    const double z_right = right_foot.translation().z();

    if (!std::isfinite(z_left) || !std::isfinite(z_right))
    {
        return SupportFoot::UNKNOWN;
    }

    // 왼발, 오른발의 높이차를 구함
    const double dz = z_left - z_right;

    // 양발의 높이 차가 5mm 이내면 두 발을 지지 상태 후보로 둔다.
    if (std::abs(dz) <= height_threshold_)
    {
        return SupportFoot::DOUBLE;
    }

    // 0.0 보다 작은면 왼발을 지지발로 판단
    if (dz < 0.0)
    {
        return SupportFoot::LEFT;
    }

    // 둘 다 아니면 오른발을 지지발로 판단
    return SupportFoot::RIGHT;
}

// 지지발 출력 함수
const char* Odometry::supportFootName(SupportFoot foot)
{
    switch (foot)
    {
        case SupportFoot::LEFT:
            return "LEFT";

        case SupportFoot::RIGHT:
            return "RIGHT";

        case SupportFoot::DOUBLE:
            return "DOUBLE";

        default:
            return "UNKNOWN";
    }
}

// 이동량 누적 함수
void Odometry::integrate(const OdometryDelta& delta)
{
    if (!delta.valid ||
        !std::isfinite(delta.dx) ||
        !std::isfinite(delta.dy) ||
        !std::isfinite(delta.dtheta))
    {
        return;
    }

    const double c = std::cos(pose_.theta);
    const double s = std::sin(pose_.theta);

    pose_.x += c * delta.dx - s * delta.dy;
    pose_.y += s * delta.dx + c * delta.dy;
    pose_.theta += delta.dtheta;

    // 각도를 -π ~ π 범위로 정규화
    pose_.theta = std::atan2(
        std::sin(pose_.theta),
        std::cos(pose_.theta));
}

// 누적 위치 반환 함수
OdometryPose Odometry::getPose() const
{
    return pose_;
}

// 실험 시작 시 로봇 좌표계에 대한 상대 위치 (누적 Pose는 그대로 유지)
OdometryPose Odometry::relativePose(const OdometryPose& origin, const OdometryPose& current)
{
    const double dx = current.x - origin.x;
    const double dy = current.y - origin.y;
    const double c = std::cos(origin.theta);
    const double s = std::sin(origin.theta);
    const double dtheta = current.theta - origin.theta;
    return {
        c * dx + s * dy,
        -s * dx + c * dy,
        std::atan2(std::sin(dtheta), std::cos(dtheta))
    };
}


OdometryDelta Odometry::update(
    const pinocchio::SE3& left_foot,
    const pinocchio::SE3& right_foot,
    SupportFoot support)
{
    OdometryDelta result;

    // 이전과 현재 모두 왼발을 지지발로 사용할 수 있는지 판단
    const bool use_left =
        (previous_support_ == SupportFoot::LEFT ||
         previous_support_ == SupportFoot::DOUBLE) &&
        (support == SupportFoot::LEFT ||
         support == SupportFoot::DOUBLE);

    // 이전과 현재 모두 오른발을 지지발로 사용할 수 있는지 판단
    const bool use_right =
        (previous_support_ == SupportFoot::RIGHT ||
         previous_support_ == SupportFoot::DOUBLE) &&
        (support == SupportFoot::RIGHT ||
         support == SupportFoot::DOUBLE);

    SupportFoot reference = SupportFoot::UNKNOWN;

    // 양발 모두 사용 가능하면 기존 기준발 유지
    if (use_left && use_right)
    {
        reference = last_reference_ == SupportFoot::RIGHT
            ? SupportFoot::RIGHT
            : SupportFoot::LEFT;
    }
    else if (use_left)
    {
        reference = SupportFoot::LEFT;
    }
    else if (use_right)
    {
        reference = SupportFoot::RIGHT;
    }

    // 상대 변환 행렬 계산
    pinocchio::SE3 delta = pinocchio::SE3::Identity();

    if (reference == SupportFoot::LEFT)
    {
        delta = previous_left_ * left_foot.inverse();
        result.valid = true;
    }
    else if (reference == SupportFoot::RIGHT)
    {
        delta = previous_right_ * right_foot.inverse();
        result.valid = true;
    }

    // 이동량 추출
    if (result.valid)
    {
        result.dx = delta.translation().x();
        result.dy = delta.translation().y();

        result.dtheta = std::atan2(
            delta.rotation()(1, 0),
            delta.rotation()(0, 0));
    }

    result.reference = reference;

    // 다음 계산에 사용할 이전 상태 저장
    previous_left_ = left_foot;
    previous_right_ = right_foot;
    previous_support_ = support;
    last_reference_ = reference;
    // 이동량 누적
    integrate(result);

    return result;
}

