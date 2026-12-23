#include "humanoid_kinematic_odometry/kinematics.hpp"

#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <stdexcept>
#include <pinocchio/algorithm/frames.hpp>

void Kinematics::initialize(const std::string& urdf_path)
{
    pinocchio::urdf::buildModel(urdf_path, model_);
    data_ = pinocchio::Data(model_);
    q_ = pinocchio::neutral(model_);

    if (!model_.existFrame("left_sole_link") || !model_.existFrame("right_sole_link"))
    {
        throw std::runtime_error("Sole frame not found");
    }

    left_sole_id_ = model_.getFrameId("left_sole_link");
    right_sole_id_ = model_.getFrameId("right_sole_link");
    
    mapping_ready_ = false;
}

const pinocchio::Model& Kinematics::getModel() const
{
    return model_;
}

// 모터 배열 순서와 피노키오 관절 순서 맞추기
void Kinematics::initializeJointMapping(const std::array<const char*, 13>& joint_names)
{
    mapping_ready_ = false;

    if (model_.nq != 13)
    {
        throw std::runtime_error("Expected 13 joint coordinates");
    }

    std::array<bool, 13> used{};

    for (std::size_t i = 0; i < joint_names.size(); ++i)
    {
        const std::string name = joint_names[i];

        if (!model_.existJointName(name))
        {
            throw std::runtime_error("Joint not found: " + name);
        }

        const auto id = model_.getJointId(name);

        if (model_.nqs[id] != 1)
        {
            throw std::runtime_error("Expected single-DOF joint: " + name);
        }

        const int index = model_.idx_qs[id];

        if (index < 0 || index >= model_.nq || used[index])
        {
            throw std::runtime_error("Invalid or duplicate q index: " + name);
        }

        q_indices_[i] = index;
        used[index] = true;
    }

    mapping_ready_ = true;
}


void Kinematics::updateJointAngles(const std::array<double, 13>& joint_angles)
{
    if (!mapping_ready_)
    {
        throw std::logic_error("Joint mapping not initialized");
    }
    for (std::size_t i = 0; i < joint_angles.size(); ++i)
    {
        q_[q_indices_[i]] = joint_angles[i];
    }
}

// q벡터 반환 함수
const Eigen::VectorXd& Kinematics::getQ() const
{
    return q_;
}
 
// 피노키오를 사용한 FK 계산
void Kinematics::computeForwardKinematics()
{
    pinocchio::framesForwardKinematics(model_, data_, q_);
}

pinocchio::SE3 Kinematics::getLeftFootPose() const
{
    return data_.oMf[left_sole_id_];
}

pinocchio::SE3 Kinematics::getRightFootPose() const
{
    return data_.oMf[right_sole_id_];
}