#include <fstream>
#include <iostream>
#include <stdexcept>
#include <yaml-cpp/yaml.h>

#include "common/config.h"
#include "utils/logger.h"

#include <filesystem>

namespace fs = std::filesystem;

namespace joint_driver
{

bool RobotConfig::isValid() const
{
    // dof 必须是正数（或按你的语义允许 0）
    if (dof == 0 || dof > 7) return false;

    // 所有关节相关的向量长度必须等于 dof
    if (joints_motor.size() != dof || joints_direction.size() != dof || min_joints.size() != dof ||
        max_joints.size() != dof || max_vels_joint.size() != dof || max_accs_joint.size() != dof ||
        joints_offset.size() != dof || home_joints.size() != dof || motors_type.size() != dof ||
        reduction_ratios.size() != dof || encoder_resolutions.size() != dof)
        return false;
    if (use_cartesian && (max_vels_pose.size() != 6 || max_accs_pose.size() != 6)) return false;

    for (std::size_t i = 0; i < dof; ++i)
    {
        if (joints_motor[i] < 0 || joints_motor[i] >= MAX_AXES) return false;
        if (min_joints[i] >= max_joints[i]) return false;
        if (max_vels_joint[i] <= 0.0) return false;
        if (max_accs_joint[i] <= 0.0) return false;
        if (reduction_ratios[i] <= 0) return false;
        if (encoder_resolutions[i] < 10 || encoder_resolutions[i] > 30) return false;
        if (joints_direction[i] != 1 && joints_direction[i] != -1) return false;
    }

    // DH 参数：四个数组长度一致，且要么为空，要么等于 dof
    if (use_cartesian)
    {
        for (std::size_t i = 0; i < max_vels_pose.size(); ++i)
        {
            if (max_vels_pose[i] <= 0.0) return false;
            if (max_accs_pose[i] <= 0.0) return false;
        }
        if (!dh.isValid() || dh.size() != dof) return false;
    }

    return true;
}

std::string RobotConfig::buildError() const
{
    auto mismatch = [this](const char* field, std::size_t got, std::size_t expected)
    {
        return std::string("  ") + field + ": expected " + std::to_string(expected) + ", got " + std::to_string(got) +
               "\n";
    };

    std::string msg = "RobotConfig '" + name + "' invalid:\n";

    if (dof == 0 || dof > 7) msg += "  dof must be in the range (0,7], got " + std::to_string(dof) + "\n";

    if (joints_motor.size() != dof) msg += mismatch("joints_motor", joints_motor.size(), dof);
    if (joints_direction.size() != dof) msg += mismatch("joints_direction", joints_direction.size(), dof);
    if (min_joints.size() != dof) msg += mismatch("min_joints", min_joints.size(), dof);
    if (max_joints.size() != dof) msg += mismatch("max_joints", max_joints.size(), dof);
    if (max_vels_joint.size() != dof) msg += mismatch("max_vels_joint", max_vels_joint.size(), dof);
    if (max_accs_joint.size() != dof) msg += mismatch("max_accs_joint", max_accs_joint.size(), dof);
    if (joints_offset.size() != dof) msg += mismatch("joints_offset", joints_offset.size(), dof);
    if (home_joints.size() != dof) msg += mismatch("home_joints", home_joints.size(), dof);
    if (motors_type.size() != dof) msg += mismatch("motors_type", motors_type.size(), dof);
    if (reduction_ratios.size() != dof) msg += mismatch("reduction_ratios", reduction_ratios.size(), dof);
    if (encoder_resolutions.size() != dof) msg += mismatch("encoder_resolutions", encoder_resolutions.size(), dof);
    if (use_cartesian)
    {
        if (max_vels_pose.size() != 6) msg += mismatch("max_vels_pose", max_vels_pose.size(), 6);
        if (max_accs_pose.size() != 6) msg += mismatch("max_accs_pose", max_accs_pose.size(), 6);
    }

    for (std::size_t i = 0; i < dof && i < joints_motor.size(); ++i)
        if (joints_motor[i] < 0 || joints_motor[i] > MAX_AXES)
            msg += "  joint " + std::to_string(i) + ": invalid motor index " + std::to_string(joints_motor[i]) + "\n";
    for (std::size_t i = 0; i < dof && i < min_joints.size() && i < max_joints.size(); ++i)
        if (min_joints[i] > max_joints[i]) msg += "  joint " + std::to_string(i) + ": min > max\n";
    for (std::size_t i = 0; i < dof && i < max_vels_joint.size(); ++i)
        if (max_vels_joint[i] <= 0.0) msg += "  joint " + std::to_string(i) + ": max_vel <= 0\n";
    for (std::size_t i = 0; i < dof && i < max_accs_joint.size(); ++i)
        if (max_accs_joint[i] <= 0.0) msg += "  joint " + std::to_string(i) + ": max_acc <= 0\n";
    for (std::size_t i = 0; i < dof && i < reduction_ratios.size(); ++i)
        if (reduction_ratios[i] <= 0) msg += "  joint " + std::to_string(i) + ": reduction_ratio <= 0\n";
    for (std::size_t i = 0; i < dof && i < encoder_resolutions.size(); ++i)
        if (encoder_resolutions[i] < 10 || encoder_resolutions[i] > 30)
            msg += "  joint " + std::to_string(i) + ": invalid encoder_resolution " +
                   std::to_string(encoder_resolutions[i]) + "\n";
    for (std::size_t i = 0; i < dof && i < joints_direction.size(); ++i)
        if (joints_direction[i] != 1 && joints_direction[i] != -1)
            msg += "  joint " + std::to_string(i) + ": direction must be +1 or -1\n";

    if (use_cartesian)
    {
        for (std::size_t i = 0; i < max_vels_pose.size(); ++i)
            if (max_vels_pose[i] <= 0.0) msg += "  pose " + std::to_string(i) + ": max_vel <= 0\n";
        for (std::size_t i = 0; i < max_accs_pose.size(); ++i)
            if (max_accs_pose[i] <= 0.0) msg += "  pose " + std::to_string(i) + ": max_acc <= 0\n";

        if (!dh.isValid()) msg += dh.buildError();
        else if (dh.size() != dof)
            msg += "  dh: size " + std::to_string(dh.size()) + " != dof " + std::to_string(dof) + "\n";
    }

    return msg;
}

bool JointConfig::fromYAML(const std::string& path, JointConfig& config)
{
    JOINT_LOG_INFO("Loading robot configuration from '{}' ...", path);

    try
    {
        YAML::Node root = YAML::LoadFile(path);

        // Robot models
        config.robots.reserve(root["robots"].size());
        for (auto node : root["robots"])
        {
            RobotConfig rc;
            rc.name          = node["name"].as<std::string>();
            rc.dof           = node["dof"].as<uint>();
            rc.use_cartesian = node["use_cartesian"].as<bool>(true);
            auto type        = node["type"].as<std::string>();
            if (!parseRobotModel(type, rc.model))
            {
                JOINT_LOG_ERROR("[{}] '{}' is not a valid robot model!", rc.name, type);
                return false;
            }

            // Joints motor indexes
            rc.joints_motor = node["joints_motor"].as<std::vector<uint>>();

            // Joint limits
            auto min_vec  = node["min_joints"].as<std::vector<double>>();
            auto max_vec  = node["max_joints"].as<std::vector<double>>();
            rc.min_joints = JointVector::Map(min_vec.data(), min_vec.size());
            rc.max_joints = JointVector::Map(max_vec.data(), max_vec.size());
            rc.min_joints.array() *= DEG2RAD;
            rc.max_joints.array() *= DEG2RAD;

            // Max velocities, max accelerations for joint
            rc.max_vels_joint = node["max_vels_joint"].as<std::vector<double>>();
            rc.max_accs_joint = node["max_accs_joint"].as<std::vector<double>>();

            // Max velocities, max accelerations for pose
            if (rc.use_cartesian)
            {
                rc.max_vels_pose = node["max_vels_pose"].as<std::vector<double>>();
                rc.max_accs_pose = node["max_accs_pose"].as<std::vector<double>>();
            }

            // Home joints
            auto home_vec  = node["home_joint"].as<std::vector<double>>();
            rc.home_joints = JointVector::Map(home_vec.data(), home_vec.size());
            rc.home_joints.array() *= DEG2RAD;

            /** Bus interface **/
            // Motor types
            auto motors_type = node["motors_type"].as<std::vector<std::string>>();
            rc.motors_type.resize(motors_type.size());
            for (uint i = 0; i < motors_type.size(); ++i)
            {
                if (!parseMotorType(motors_type[i], rc.motors_type[i]))
                {
                    JOINT_LOG_ERROR("[{}] '{}' is not a valid motor type!", rc.name, motors_type[i]);
                    return false;
                }
            }
            // Reduction ratios, encoder resolutions
            rc.reduction_ratios    = node["reduction_ratios"].as<std::vector<int>>();
            rc.encoder_resolutions = node["encoder_resolutions"].as<std::vector<int>>();

            // Joint directions
            rc.joints_direction = node["joints_direction"].as<std::vector<int>>();

            // Joint offsets
            auto offset_vec  = node["joints_offset"].as<std::vector<double>>();
            rc.joints_offset = JointVector::Map(offset_vec.data(), offset_vec.size());
            rc.joints_offset.array() *= DEG2RAD;

            /** DH parameters **/
            auto dh = node["dh"];
            if (dh && rc.use_cartesian)
            {
                rc.dh.a     = dh["a"].as<std::vector<double>>();
                rc.dh.alpha = dh["alpha"].as<std::vector<double>>();
                rc.dh.d     = dh["d"].as<std::vector<double>>();
                rc.dh.theta = dh["theta"].as<std::vector<double>>();
            }
            config.robots.push_back(std::move(rc));
            config.axis_count += rc.dof;
            for (uint i = 0; i < rc.joints_motor.size(); ++i)
                if (config.axis_max_ind < rc.joints_motor[i]) config.axis_max_ind = rc.joints_motor[i];
        }

        // Communication config
        std::string comm_type = root["communication"]["type"].as<std::string>();
        JOINT_LOG_INFO("Communication type: {}", comm_type);
        if (comm_type == "ec")
        {
            config.comm.type = CommConfig::Type::EtherCAT;

            auto ec                            = root["communication"]["ec"];
            config.comm.ethercat.master_index  = ec["master_index"].as<int>(0);
            config.comm.ethercat.cycle_time_ns = ec["cycle_time_ns"].as<int64_t>(2000000);
            config.comm.ethercat.shift_time_ns = ec["shift_time_ns"].as<int64_t>(0);
            config.comm.ethercat.eni_file      = ec["eni_file"].as<std::string>("");
            if (!config.comm.ethercat.eni_file.empty())
            {
                fs::path p(path);
                config.comm.ethercat.eni_file = (p.parent_path() / config.comm.ethercat.eni_file).string();
                if (!fs::exists(config.comm.ethercat.eni_file))
                {
                    JOINT_LOG_ERROR("ENI file '{}' does not exist!", config.comm.ethercat.eni_file);
                    return false;
                }
            }

            // RT
            config.comm.ethercat.rt_priority           = ec["rt_priority"].as<int>(90);
            config.comm.ethercat.rt_affinity           = ec["rt_affinity"].as<int>(1);
            config.comm.ethercat.trajectory_queue_size = ec["trajectory_queue_size"].as<int>(4096);
        }
        else if (comm_type == "can")
        {
            config.comm.type = CommConfig::Type::CAN;
            // Parse CAN config if needed
        }
        else if (comm_type == "sim")
        {
            config.comm.type = CommConfig::Type::Sim;

            auto sim                      = root["communication"]["sim"];
            config.comm.sim.dof           = sim["dof"].as<int>(0);
            config.comm.sim.cycle_time_ns = sim["cycle_time_ns"].as<int64_t>(2000000);
            config.comm.sim.use_cur_joint = sim["use_cur_joint"].as<bool>();

            auto cur_joint            = sim["cur_joint"].as<std::vector<double>>();
            config.comm.sim.cur_joint = JointVector::Map(cur_joint.data(), cur_joint.size());
            config.comm.sim.cur_joint.array() *= DEG2RAD;
        }
    }
    catch (const YAML::Exception& e)
    {
        JOINT_LOG_ERROR("Failed to parse YAML '{}', error: {}!", path, e.what());
        return false;
    }
    catch (const std::exception& e)
    {
        JOINT_LOG_ERROR("Failed to load config '{}', error: {}!", path, e.what());
        return false;
    }

    JOINT_LOG_INFO("Load robot configuration successfully.");
    return true;
}

bool JointConfig::isValid() const
{
    std::string error_msg;
    for (auto& model : robots)
        if (model.isValid() == false) error_msg += model.buildError();

    if (error_msg.empty()) return true;

    JOINT_LOG_ERROR("Invalid robot configuration: {}", error_msg);
    return false;
}

std::string JointConfig::print() const
{
    std::stringstream ss;
    ss << std::endl << "==== Robot Configuration ====" << std::endl;
    for (auto& model : robots)
    {
        ss << "Name: " << model.name << std::endl;
        ss << "Model: " << toString(model.model) << std::endl;
        ss << "DOF: " << model.dof << std::endl;
        ss << "Use Cartesian: " << (model.use_cartesian ? "Yes" : "No") << std::endl;

        for (uint i = 0; i < model.min_joints.size(); ++i)
        {
            ss << "  [Joint " << i << "] info:" << std::endl;
            ss << "    Motor index: " << model.joints_motor[i] << ", Direction: " << model.joints_direction[i]
               << std::endl;
            ss << "    Limits (deg): [" << std::fixed << std::setprecision(1) << model.min_joints[i] * RAD2DEG << ", "
               << model.max_joints[i] * RAD2DEG << "]" << std::endl;
            ss << "    Joint Max vel: " << std::fixed << std::setprecision(3) << model.max_vels_joint[i]
               << " rad/s, Max acc: " << model.max_accs_joint[i] << " rad/s^2" << std::endl;
            ss << "    Motor type: " << toString(model.motors_type[i]) << std::endl;
            ss << "    Reduction ratio: " << model.reduction_ratios[i]
               << ", Encoder resolution: " << model.encoder_resolutions[i] << std::endl;
            ss << "    Joints offset (deg): " << std::fixed << std::setprecision(1) << model.joints_offset[i] * RAD2DEG
               << ", Home joint (deg): " << model.home_joints[i] * RAD2DEG << std::endl;
        }
        if (model.use_cartesian)
        {
            ss << "Pose Max vel: [" << std::fixed << std::setprecision(4) << model.max_vels_pose[0] << ", "
               << model.max_vels_pose[1] << ", " << model.max_vels_pose[2] << "] m/s, [" << model.max_vels_pose[3]
               << ", " << model.max_vels_pose[4] << ", " << model.max_vels_pose[5] << "] rad/s" << std::endl;
            ss << "Pose Max acc: [" << std::fixed << std::setprecision(4) << model.max_accs_pose[0] << ", "
               << model.max_accs_pose[1] << ", " << model.max_accs_pose[2] << "] m/s^2, [" << model.max_accs_pose[3]
               << ", " << model.max_accs_pose[4] << ", " << model.max_accs_pose[5] << "] rad/s^2" << std::endl;
            ss << "DH parameters:" << std::endl;
            ss << "  a: " << formatVector(model.dh.a, -1, 4) << std::endl;
            ss << "  alpha: " << formatVector(model.dh.alpha, -1, 4) << std::endl;
            ss << "  d: " << formatVector(model.dh.d, -1, 4) << std::endl;
            ss << "  theta: " << formatVector(model.dh.theta, -1, 4) << std::endl;
        }
        ss << std::endl;
    }

    ss << "Communication type: ";
    switch (comm.type)
    {
        case CommConfig::Type::EtherCAT:
            ss << "EtherCAT" << std::endl;
            ss << "  Cycle time (ns): " << comm.ethercat.cycle_time_ns
               << "  Shift time (ns): " << comm.ethercat.shift_time_ns << std::endl;
            ss << "  Master index: " << comm.ethercat.master_index << ", RT priority: " << comm.ethercat.rt_priority
               << ", RT affinity: " << comm.ethercat.rt_affinity << std::endl;
            ss << "  Trajectory queue size: " << comm.ethercat.trajectory_queue_size << std::endl;
            if (!comm.ethercat.eni_file.empty()) ss << "  ENI file: " << comm.ethercat.eni_file << std::endl;
            break;
        case CommConfig::Type::CAN:
            ss << "CAN" << std::endl;
            break;
        case CommConfig::Type::Sim:
            ss << "Simulation" << std::endl;
            ss << "  DOF: " << comm.sim.dof << std::endl;
            ss << "  Cycle time: " << comm.sim.cycle_time_ns << " ns" << std::endl;
            ss << "  Use current joint: " << (comm.sim.use_cur_joint ? "true" : "false") << std::endl;
            ss << "  Current joint: " << formatJoint(comm.sim.cur_joint) << std::endl;
            break;
    }

    ss << "=============================";
    return ss.str();
}

} // namespace joint_driver