// tianji_robot.h
#pragma once

#include "HCRobot.h"  // 确保 RobotInterface 和 RobotFactory 已声明
#include <memory>
#include <cmath>
class tianji_robot : public RobotInterface
{
private:
    std::string current_ip;

public:
    tianji_robot() = default;
    ~tianji_robot() override = default;

    // --- 单臂接口 ---
    std::vector<JointPos> MoveJ(const JointPos& targetPos, double vel, const OptParams& opt) override;
    std::vector<CartesianPos> MoveL(const CartesianPos& targetPos, double vel, const OptParams& opt) override;
    bool Servo_MoveJ(const std::vector<JointPos>& targetPos, double vel, const OptParams& opt) override;
    bool Servo_MoveL(const std::vector<CartesianPos>& targetPos, double vel, const OptParams& opt) override;

    // 获取状态
    bool getActJoint(JointPos& pos, const OptParams& opt) override;
    bool getActPos(CartesianPos& pos, const ToolParam& tool, const OptParams& opt) override;
    bool getActJointTorque(Torque& torque, const OptParams& opt) override;
    bool getActCartForce(Torque& force, const OptParams& opt) override;

    // 正逆解
    bool ForwardKine(const JointPos& targetPos, const ToolParam& tool, CartesianPos& pos, const OptParams& opt) override;
    bool InverseKine(const CartesianPos& targetPos, const JointPos& q0, const ToolParam& tool, JointPos& q, const OptParams& opt) override;

    // 错误码
    int GetErrorID(const OptParams& opt) override;

    // 双臂接口
    bool ForwardKineDUL(const DUL_JointPos& targetPos, const DUL_ToolParam& tool, DUL_CartesianPos& pos, const OptParams& opt) override;
    bool InverseKineDUL(const DUL_CartesianPos& Targetpos, const DUL_JointPos& q0, const DUL_ToolParam& tool, DUL_JointPos& q, const OptParams& opt) override;
    std::vector<DUL_JointPos> MoveJDUL(const DUL_JointPos& targetPos, double vel, const OptParams& opt) override;
    std::vector<DUL_CartesianPos> MoveLDUL(const DUL_CartesianPos& targetPos, double vel, const OptParams& opt) override;
    bool Servo_MoveJDUL(const std::vector<DUL_JointPos>& targetPos, double vel, const OptParams& opt) override;
    bool Servo_MoveLDUL(const std::vector<DUL_CartesianPos>& targetPos, double vel, const OptParams& opt) override;
    bool getActJointDUL(DUL_JointPos& pos, const OptParams& opt) override;
    bool getActPosDUL(DUL_CartesianPos& pos, const DUL_ToolParam& tool, const OptParams& opt) override;
    bool getActJointTorqueDUL(DUL_Torque& torque, const OptParams& opt) override;
    bool getActCartForceDUL(DUL_CartesianTorque& force, const OptParams& opt) override;

    // 连接管理
    bool connect(const std::string& ip) override;
    bool disconnect() override;

    // 工具函数（声明为 static）
    static bool Solve6x6_GaussJordan(const double A[6][6], const double b[6], double x[6]);
    static bool JointsTorque2Wrench(const double J[6][7], const double tau[7], double wrench[6]);
    //double K[2][7] = {{2,2,2,1.6,1,1,1},{2000,2000,2000,60,60,60,20}};
    //double D[2][7] = {{0.4,0.4,0.4,0.4,0.4,0.4,0.4},{0.4,0.4,0.4,0.4,0.4,0.4,0.4}};
    bool set_motion_mode(int motion_type, double K[2][7] ,double D[2][7],int dgtype,DUL_ToolParam tool) ;
    bool checkInpos();
    std::array<bool, 2> compare_poses(const DUL_CartesianPos& p1, const DUL_CartesianPos& p2);
private:
    bool m_initialized;
    bool Init_Robot();
    bool ensureEnabled();   // 上使能并切到位置模式（1）
        // 定义位置和角度的容差（可根据实际需求调整）
    double POS_EPS;
    double ORI_EPS;
};

class tianji_robotFactory {
    public:
        static std::unique_ptr<RobotInterface> CreateRobot();
    };

struct ArmConfig {
    std::string side;   // "left", "right", "dul"
    std::string mode;   // "zsp", "force"
    std::vector<double> values;
};

