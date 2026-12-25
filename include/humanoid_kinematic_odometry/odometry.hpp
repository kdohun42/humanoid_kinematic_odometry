#pragma once

#include <pinocchio/multibody.hpp>

enum class SupportFoot
{
    LEFT,
    RIGHT,
    DOUBLE,
    UNKNOWN
};

// 이동향 저장 구조체
struct OdometryDelta
{
    double dx = 0.0;
    double dy = 0.0;
    double dtheta = 0.0;

    bool valid = false;
    SupportFoot reference = SupportFoot::UNKNOWN;
};

// 누적 위치 저장
struct OdometryPose
{
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
};

class Odometry
{
public:
    SupportFoot detectSupportFoot(const pinocchio::SE3& left_foot, const pinocchio::SE3& right_foot) const;

    static const char* supportFootName(SupportFoot foot);


    OdometryDelta update(
    const pinocchio::SE3& left_foot,
    const pinocchio::SE3& right_foot,
    SupportFoot support
    );

    OdometryPose getPose() const;
    static OdometryPose relativePose(const OdometryPose& origin, const OdometryPose& current);

private:

    static constexpr double height_threshold_ = 0.005;

    // 이동량 계산 변수
    pinocchio::SE3 previous_left_ = pinocchio::SE3::Identity();
    pinocchio::SE3 previous_right_ = pinocchio::SE3::Identity();
    SupportFoot previous_support_ = SupportFoot::UNKNOWN;
    SupportFoot last_reference_ = SupportFoot::UNKNOWN;

    OdometryPose pose_;
    void integrate(const OdometryDelta& delta);
};
