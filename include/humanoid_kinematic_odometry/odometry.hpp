#pragma once

#include <pinocchio/multibody.hpp>

enum class SupportFoot
{
    LEFT,
    RIGHT,
    DOUBLE,
    UNKNOWN
};

class Odometry
{
public:
    SupportFoot detectSupportFoot(
        const pinocchio::SE3& left_foot,
        const pinocchio::SE3& right_foot) const;

    static const char* supportFootName(SupportFoot foot);

private:

    static constexpr double height_threshold_ = 0.005;
};