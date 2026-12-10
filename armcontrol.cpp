#include "armcontrol.h"
#include "param.h"

ArmControl::ArmControl(): m_initialized(false)
{}

ArmControl::~ArmControl()
{
    if(m_initialized) m_robot->disconnect();
}

bool ArmControl::init(std::string &ip)
{
    if(m_initialized) return true;
    tianji_robotFactory factory;
    m_robot = factory.CreateRobot();
    if (!m_robot)
    {
        g_logger->error("[Robot] Failed to create robot!");
        return false;
    }
    if (!m_robot->connect(ip))
    {
        g_logger->error("[Robot] Failed to connect {}!", ip);
        return false;
    }
    g_logger->info("[Robot] Connect to {} succeed.", ip);
    m_initialized = true;
    return true;
}

// mode: 0-位置模式, 1-力模式
bool ArmControl::setMode(int mode)
{
    if(!m_initialized)
    {
        g_logger->error("[Robot] Robot not connected!");
        return false;
    }
    double K[2][7] = {{2, 2, 2, 1.6, 1, 1, 1},
        {6000, 6000, 6000, 60, 60, 60, 20}};
    double D[2][7] = {{0.4, 0.4, 0.4, 0.4, 0.4, 0.4, 0.4},
        {0.4, 0.4, 0.4, 0.4, 0.4, 0.4, 0.4}};
    DUL_ToolParam tool;
    tool.left.tool  = {0, 0, 0, 0, 0, 0};
    tool.right.tool = {0, 0, 0, 0, 0, 0};
    double default_val[10] = {1.103412, 0, 0, 0, 0.001000,
        0.000000, 0.000000,  0.001000,  0.000000,  0};
    double default_val1[10] = {1, 0, 0, 0, 0,
        0.000000, 0.000000,  0.001000,  0.000000, 0};
    for (int i = 0; i < 10; ++i)
    {
        tool.left.dynPara[i] = default_val[i];
        tool.right.dynPara[i] = default_val1[i];
    }

    int motion_type = 0, dgtype = 0;
    if(mode == 1)
    {
        motion_type = 1;
        dgtype = 1;
    }
    if (!m_robot->set_motion_mode(motion_type, K, D, dgtype, tool))
    {
        g_logger->error("[Robot] Set mode {} failed.", mode == 1 ? "DRAG" : "POSITION");
        return false;
    }

    g_logger->info("[Robot] Set mode {} succeed.", mode == 1 ? "DRAG" : "POSITION");
    return true;
}

bool ArmControl::getCurrentJoint(std::vector<std::vector<double>> &joints)
{
    if(!m_initialized)
    {
        g_logger->error("[Robot] Robot not connected!");
        return false;
    }

    DUL_JointPos joint;
    OptParams opt;
    if (!m_robot->getActJointDUL(joint, opt))
    {
        g_logger->error("[Robot] Get joint failed!");
        return false;
    }
    joints.clear();
    joints.push_back(joint.left.q);
    joints.push_back(joint.right.q);

    return true;
}

bool ArmControl::getCurrentCartesian(std::vector<std::vector<double>> &cartes)
{
    if(!m_initialized)
    {
        g_logger->error("[Robot] Robot not connected!");
        return false;
    }

    DUL_CartesianPos carte;
    DUL_ToolParam tool;
    tool.left.tool  = {0, 0, 0, 0, 0, 0}; // 暂时不带工具参数
    tool.right.tool = {0, 0, 0, 0, 0, 0};
    OptParams opt;
    if (!m_robot->getActPosDUL(carte, tool, opt))
    {
        g_logger->error("[Robot] Get cartesian pose failed!");
        return false;
    }
    cartes.clear();
    std::vector<double> carte_vec;
    carte_vec.push_back(carte.left.x);
    carte_vec.push_back(carte.left.y);
    carte_vec.push_back(carte.left.z);
    carte_vec.push_back(carte.left.rx);
    carte_vec.push_back(carte.left.ry);
    carte_vec.push_back(carte.left.rz);
    cartes.push_back(carte_vec);
    carte_vec.clear();
    carte_vec.push_back(carte.right.x);
    carte_vec.push_back(carte.right.y);
    carte_vec.push_back(carte.right.z);
    carte_vec.push_back(carte.right.rx);
    carte_vec.push_back(carte.right.ry);
    carte_vec.push_back(carte.right.rz);
    cartes.push_back(carte_vec);

    g_logger->info("[Robot] Get current cartesian: \n"
       "    left: x={:.2f}, y={:.2f}, z={:.2f}, rx={:.2f}, ry={:.2f}, rz={:.2f}\n"
       "   right: x={:.2f}, y={:.2f}, z={:.2f}, rx={:.2f}, ry={:.2f}, rz={:.2f}",
       carte.left.x, carte.left.y, carte.left.z, carte.left.rx, carte.left.ry, carte.left.rz,
       carte.right.x, carte.right.y, carte.right.z, carte.right.rx, carte.right.ry, carte.right.rz);
    return true;
}

bool ArmControl::movePoseByJoint(const DUL_CartesianPos &tar_carte, OptParams &opt)
{
    if(!m_initialized)
    {
        g_logger->error("[Robot] Robot not connected!");
        return false;
    }

    DUL_JointPos cur_joint, tar_joint;
    OptParams opt_get;
    if (!m_robot->getActJointDUL(cur_joint, opt_get))
    {
        g_logger->error("[Robot] Get joint failed!");
        return false;
    }

    DUL_ToolParam tool;
    tool.left.tool  = {0, 0, 0, 0, 0, 0}; // 暂时不带工具参数
    tool.right.tool = {0, 0, 0, 0, 0, 0};
    if(!m_robot->InverseKineDUL(tar_carte, cur_joint, tool, tar_joint, opt))
    {
        g_logger->error("[Robot] Get inverse kine failed!");
        return false;
    }

    m_robot->MoveJDUL(tar_joint, 5, opt);
    return true;
}

bool ArmControl::homeBoth()
{
    if(!m_initialized)
    {
        g_logger->error("[Robot] Robot not connected!");
        return false;
    }
    OptParams opt;
    DUL_JointPos cur;
    cur.left.q.clear();
    cur.right.q.clear();
    if (!m_robot->getActJointDUL(cur, opt))
    {
        g_logger->error("[Robot] Get joint failed!");
        return false;
    }
    bool home = true;
    for (int j = 0; j < 7; ++j)
        if (std::fabs(cur.left.q[j]) > 1.0 || std::fabs(cur.right.q[j]) > 1.0) { home = false; break; }
    if (home) return true;

    g_logger->info("[Robot] Homing both arms before calibration ...");
    DUL_JointPos zero;
    zero.left.q.assign(7, 0.0);
    zero.right.q.assign(7, 0.0);
    m_robot->MoveJDUL(zero, 5, opt);
    return true;
}

void ArmControl::moveJ(const std::vector<std::vector<double>> &joints)
{
    if(!m_initialized)
    {
        g_logger->error("[Robot] Robot not connected!");
        return;
    }
    if(joints.size() != 2 || joints[0].size() != 7 || joints[1].size() != 7)
    {
        g_logger->error("[Robot] moveJ joints num wrong!");
        return;
    }
    DUL_JointPos tar_joint;
    tar_joint.left.q = joints[0];
    tar_joint.right.q = joints[1];
    OptParams opt;

    m_robot->MoveJDUL(tar_joint, 5, opt);
}

bool ArmControl::zeroArm(const bool left_flag)
{
    if(!m_initialized)
    {
        g_logger->error("[Robot] Robot not connected!");
        return false;
    }

    OptParams opt;
    DUL_JointPos cur_joint;
    if (!m_robot->getActJointDUL(cur_joint, opt))
    {
        g_logger->error("[Robot] Get joint failed!");
        return false;
    }
    DUL_JointPos tar_joint = cur_joint;

    if(left_flag) tar_joint.left.q = std::vector<double>(7, 0.0);
    else tar_joint.right.q = std::vector<double>(7, 0.0);
    m_robot->MoveJDUL(tar_joint, 5, opt);
    return true;
}

