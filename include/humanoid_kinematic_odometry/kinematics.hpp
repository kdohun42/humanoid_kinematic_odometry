#pragma once

#include <pinocchio/multibody.hpp>
#include <string>
#include <array>
#include <Eigen/Core>

class Kinematics
{
public:
    void initialize(const std::string& urdf_path);

    const pinocchio::Model& getModel() const;

    void initializeJointMapping( const std::array<const char*, 13>& joint_names);
    void updateJointAngles(const std::array<double, 13>& joint_angles);
    const Eigen::VectorXd& getQ() const;

    // kinematic 관련 함수
    void computeForwardKinematics();
    pinocchio::SE3 getLeftFootPose() const;
    pinocchio::SE3 getRightFootPose() const;

private:
    pinocchio::Model model_;
    pinocchio::Data data_;
    Eigen::VectorXd q_;

    std::array<int, 13> q_indices_{};
    bool mapping_ready_ = false;

    // 엔드 이펙터 좌표 
    pinocchio::FrameIndex left_sole_id_{}; // 왼발 발바닥
    pinocchio::FrameIndex right_sole_id_{}; // 오른발 발바닥
};