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