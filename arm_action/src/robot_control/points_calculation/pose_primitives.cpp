#include "pose_primitives.h"
#include "../common_code/auxiliary_tools.h"
#include "../common_code/math_utils.h"

// 单臂点位计算，先位移再旋转
CartesianPose calcSingleArmPos(const Eigen::Matrix4d& T_box, 
                               const Eigen::Matrix4d& T12, 
                               const flangeOffset& params)
{
    Eigen::Matrix4d T_work = T12;
    T_work(0, 3) += params.x;
    T_work(1, 3) += params.y;
    T_work(2, 3) += params.z;
    if (params.yaw != 0.0 || params.pitch != 0.0 || params.roll != 0.0) {
        Eigen::Matrix4d offsetR = eulerToMatrix4d(0, 0, 0, 
                                                  params.yaw, 
                                                  params.pitch, 
                                                  params.roll);
        T_work = T_work * offsetR;
    }
    
    CartesianPose pos = Tr2Pos(T_box * T_work);
    return pos;
}

// 双臂点位计算
void calcDualArmPos(const Eigen::Matrix4d& T_boxl, 
                    const Eigen::Matrix4d& T_boxr, 
                    const Eigen::Matrix4d& T12L, 
                    const Eigen::Matrix4d& T12R, 
                    const DualFlangeOffset& params, 
                    CartesianPose pos[2])
{
    pos[0] = calcSingleArmPos(T_boxl, T12L, params.left);
    pos[1] = calcSingleArmPos(T_boxr, T12R, params.right);
}
