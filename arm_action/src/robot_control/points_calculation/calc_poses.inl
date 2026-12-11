#include "pose_primitives.h"
#include "../common_code/math_utils.h"

inline void calcPosition2(const Eigen::Matrix4d& T_boxl, 
                          const Eigen::Matrix4d& T_boxr, 
                          const Eigen::Matrix4d& T12L, 
                          const Eigen::Matrix4d& T12R,
                          CartesianPose pos[2])
{
  DualFlangeOffset params;
  calcDualArmPos(T_boxl, T_boxr, T12L, T12R, params, pos);
}

inline void calcPosition22(const Eigen::Matrix4d& T_boxl, 
                           const Eigen::Matrix4d& T_boxr, 
                           const Eigen::Matrix4d& T12L, 
                           const Eigen::Matrix4d& T12R, 
                           CartesianPose pos[2])
{
  const double box_ratio = GlobalConfig::config.unstack_box_ratio;
  const double downL = GlobalConfig::config.up_L - GlobalConfig::config.catch_L;
  DualFlangeOffset params;
  params.left.x = -box_ratio;
  params.right.x = box_ratio;
  params.left.y = -downL;
  params.right.y = -downL;
  calcDualArmPos(T_boxl, T_boxr, T12L, T12R, params, pos);
}

inline void calcPosition9(const Eigen::Matrix4d& T_boxl, 
                          const Eigen::Matrix4d& T_boxr, 
                          const Eigen::Matrix4d& T12L, 
                          const Eigen::Matrix4d& T12R,
                          CartesianPose pos[2])
{
    const double offset = GlobalConfig::config.unstack_modify_arm_angle_dis;

    DualFlangeOffset params;
    params.left.x = -offset;
    params.right.x = offset;
    calcDualArmPos(T_boxl, T_boxr, T12L, T12R, params, pos);
}

inline void calcPosition8(const Eigen::Matrix4d& T_boxl, 
                          const Eigen::Matrix4d& T_boxr, 
                          const Eigen::Matrix4d& T12L, 
                          const Eigen::Matrix4d& T12R,
                          CartesianPose pos[2])
{
    const double offset = GlobalConfig::config.unstack_modify_arm_angle_dis;
    const double theta  = GlobalConfig::config.unstack_modify_arm_angle * d2r;
    const auto& roll = GlobalConfig::config.unstack_modify_arm_angle_roll;

    DualFlangeOffset params;
    params.left.x = -offset;
    params.left.yaw = theta;
    params.left.roll = -roll[0] * d2r;

    params.right.x = offset;
    params.right.yaw = -theta;
    params.right.roll = roll[1] * d2r;
    calcDualArmPos(T_boxl, T_boxr, T12L, T12R, params, pos);
}

inline void calcPosition3(const Eigen::Matrix4d& T_boxl, 
                          const Eigen::Matrix4d& T_boxr, 
                          const Eigen::Matrix4d& T12L, 
                          const Eigen::Matrix4d& T12R,
                          CartesianPose pos[2], 
                          int& layer)
{
  double L1 = GlobalConfig::config.unstack_L1;
  const double offset = GlobalConfig::config.unstack_modify_arm_angle_dis;
  const double theta = GlobalConfig::config.unstack_modify_arm_angle * d2r;
  const auto& roll = GlobalConfig::config.unstack_modify_arm_angle_roll;
  if(layer == 0) L1 = GlobalConfig::config.bottom_unstack_L1;

  Eigen::Matrix4d T19L = T12L, T19R = T12R;
  T19L(0, 3) -= offset;
  T19R(0, 3) += offset;
  Eigen::Matrix4d R98L = eulerToMatrix4d(0, 0, 0, theta, 0, -roll[0] * d2r);
  Eigen::Matrix4d R98R = eulerToMatrix4d(0, 0, 0, -theta, 0, roll[1] * d2r);
  Eigen::Matrix4d T13L = T19L * R98L;
  Eigen::Matrix4d T13R = T19R * R98R;

  DualFlangeOffset params;
  params.left.x = -L1;
  params.right.x = +L1;
  calcDualArmPos(T_boxl, T_boxr, T13L, T13R, params, pos);
}

inline void calcPosition33(const Eigen::Matrix4d& T_boxl, 
                           const Eigen::Matrix4d& T_boxr, 
                           const Eigen::Matrix4d& T12L, 
                           const Eigen::Matrix4d& T12R, 
                           CartesianPose pos[2])
{
  double L1 = GlobalConfig::config.unstack_L1;
  const double offset = GlobalConfig::config.unstack_modify_arm_angle_dis;
  const double theta = GlobalConfig::config.unstack_modify_arm_angle * d2r;
  const double downL = GlobalConfig::config.up_L - GlobalConfig::config.catch_L;

  Eigen::Matrix4d T19L = T12L, T19R = T12R;
  T19L(0,3) -= offset;
  T19R(0,3) += offset;
  Eigen::Matrix4d R98L = eulerToMatrix4d(0, 0, 0, theta, 0, 0 * d2r);
  Eigen::Matrix4d R98R = eulerToMatrix4d(0, 0, 0, -theta, 0, 0 * d2r);
  Eigen::Matrix4d T13L = T19L * R98L;
  Eigen::Matrix4d T13R = T19R * R98R;

  DualFlangeOffset params;
  params.left.x = -L1;
  params.left.y = -downL;

  params.right.x = L1;
  params.right.y = -downL;
  calcDualArmPos(T_boxl, T_boxr, T13L, T13R, params, pos);
}

inline void calcPosition7(const Eigen::Matrix4d& T_boxl, 
                          const Eigen::Matrix4d& T_boxr, 
                          const Eigen::Matrix4d& T12L, 
                          const Eigen::Matrix4d& T12R,
                          CartesianPose pos[2], 
                          std::array<double, 3> BoxSize, 
                          int& layer)
{
  double L1 = GlobalConfig::config.unstack_L1;
  const double offset = GlobalConfig::config.unstack_modify_arm_angle_dis;
  const double theta = GlobalConfig::config.unstack_modify_arm_angle * d2r;
  const auto& roll = GlobalConfig::config.unstack_modify_arm_angle_roll;
  const double up_ratio = GlobalConfig::config.unstack_up_ratio;
  const double offset_y_dis = -BoxSize[2] * up_ratio;
  if(layer == 0) L1 = GlobalConfig::config.bottom_unstack_L1;

  Eigen::Matrix4d T19L = T12L, T19R = T12R;
  T19L(0,3) -= offset;
  T19R(0,3) += offset;
  Eigen::Matrix4d R98L = eulerToMatrix4d(0, 0, 0, theta, 0, -roll[0] * d2r);
  Eigen::Matrix4d R98R = eulerToMatrix4d(0, 0, 0, -theta, 0, roll[1] * d2r);
  Eigen::Matrix4d T13L = T19L * R98L;
  Eigen::Matrix4d T13R = T19R * R98R;

  DualFlangeOffset params;
  params.left.x = -L1;
  params.left.y = offset_y_dis;

  params.right.x = L1;
  params.right.y = offset_y_dis;
  calcDualArmPos(T_boxl, T_boxr, T13L, T13R, params, pos);
}

inline void calcPosition4(const Eigen::Matrix4d& T_boxl, 
                          const Eigen::Matrix4d& T_boxr, 
                          const Eigen::Matrix4d& T12L, 
                          const Eigen::Matrix4d& T12R,
                          CartesianPose pos[2], 
                          std::array<double, 3> BoxSize)
{
  double L1 = GlobalConfig::config.unstack_L1;
  const double L2 = GlobalConfig::config.unstack_L2;
  const double offset = GlobalConfig::config.unstack_modify_arm_angle_dis;
  const double theta = GlobalConfig::config.unstack_modify_arm_angle * d2r;
  const auto& roll = GlobalConfig::config.unstack_modify_arm_angle_roll;
  const double up_ratio = GlobalConfig::config.unstack_up_ratio;
  const double offset_y_dis = -BoxSize[2] * up_ratio;

  Eigen::Matrix4d T19L = T12L, T19R = T12R;
  T19L(0,3) -= offset;
  T19R(0,3) += offset;
  Eigen::Matrix4d R98L = eulerToMatrix4d(0, 0, 0, theta, 0, -roll[0] * d2r);
  Eigen::Matrix4d R98R = eulerToMatrix4d(0, 0, 0, -theta, 0, roll[1] * d2r);
  Eigen::Matrix4d T13L = T19L * R98L;
  Eigen::Matrix4d T13R = T19R * R98R;

  DualFlangeOffset params;
  params.left.x = -offset;
  params.left.y = offset_y_dis;
  params.left.z = -L2;

  params.right.x = offset;
  params.right.y = offset_y_dis;
  params.right.z = -L2;
  calcDualArmPos(T_boxl, T_boxr, T13L, T13R, params, pos);
}

inline void calcPosition44(const Eigen::Matrix4d& T_boxl, 
                           const Eigen::Matrix4d& T_boxr, 
                           const Eigen::Matrix4d& T12L, 
                           const Eigen::Matrix4d& T12R, 
                           CartesianPose pos[2])
{
  double L1 = GlobalConfig::config.unstack_L1;
  const double L2 = GlobalConfig::config.unstack_L2;
  const double offset = GlobalConfig::config.unstack_modify_arm_angle_dis;

  DualFlangeOffset params;
  params.left.x = -offset - L1;
  params.left.z = -L2;

  params.right.x = offset + L1;
  params.right.z = -L2;
  calcDualArmPos(T_boxl, T_boxr, T12L, T12R, params, pos);
}

inline void calcPosition5(const Eigen::Matrix4d& T_boxl, 
                          const Eigen::Matrix4d& T_boxr, 
                          const Eigen::Matrix4d& T12L, 
                          const Eigen::Matrix4d& T12R,
                          CartesianPose pos[2])
{
  const double L3 = GlobalConfig::config.L3;

  DualFlangeOffset params;
  params.left.y = -L3;
  params.right.y = -L3;
  calcDualArmPos(T_boxl, T_boxr, T12L, T12R, params, pos);
}

inline void calcSweepPosition1(const Eigen::Matrix4d& T_boxl, 
                               const Eigen::Matrix4d& T_boxr, 
                               const Eigen::Matrix4d& T12L, 
                               const Eigen::Matrix4d& T12R, 
                               CartesianPose pos[2], 
                               std::array<double, 3> BoxSize)
{
  const double L2 = GlobalConfig::config.sweep_L2;
  const double L1 = GlobalConfig::config.sweep_L1;
  const double up_ratio = GlobalConfig::config.unstack_up_ratio;
  const double offset_y_dis = -BoxSize[2] * up_ratio;
  const double offset_z_dis = -(BoxSize[1] / 2.0 + L2);

  DualFlangeOffset params;
  params.left.x = -L1;
  params.left.y = offset_y_dis;
  params.left.z = offset_z_dis;

  params.right.x = L1;
  params.right.y = offset_y_dis;
  params.right.z = offset_z_dis;
  calcDualArmPos(T_boxl, T_boxr, T12L, T12R, params, pos);
}

inline void calcSweepPosition11(const Eigen::Matrix4d& T_boxl, 
                                const Eigen::Matrix4d& T_boxr, 
                                const Eigen::Matrix4d& T12L, 
                                const Eigen::Matrix4d& T12R, 
                                CartesianPose pos[2], 
                                std::array<double, 3> BoxSize)
{
  const double sweep_L1 = GlobalConfig::config.sweep_L1;
  const double sweep_L2 = GlobalConfig::config.sweep_L2;
  const double sweep_L3 = GlobalConfig::config.sweep_L3;
  const double sweep_L4 = GlobalConfig::config.sweep_L4;
  const double up_ratio = GlobalConfig::config.unstack_up_ratio;
  const double offset_x_dis = sweep_L1 - sweep_L4 + 50;
  const double offset_y_dis = -BoxSize[2] * up_ratio;
  const double offset_z_dis = -(BoxSize[1] / 2.0 + sweep_L2 - sweep_L3);

  DualFlangeOffset params;
  params.left.x = -offset_x_dis;
  params.left.y = offset_y_dis;
  params.left.z = offset_z_dis;

  params.right.x = offset_x_dis;
  params.right.y = offset_y_dis;
  params.right.z = offset_z_dis;
  calcDualArmPos(T_boxl, T_boxr, T12L, T12R, params, pos);
}

inline void calcSweepPosition2(const Eigen::Matrix4d& T_boxl, 
                               const Eigen::Matrix4d& T_boxr, 
                               const Eigen::Matrix4d& T12L, 
                               const Eigen::Matrix4d& T12R, 
                               CartesianPose pos[2], 
                               std::array<double, 3> BoxSize)
{
  const double L1 = GlobalConfig::config.sweep_L1/1.5;
  const double L2 = GlobalConfig::config.sweep_L2;
  const double L3 = GlobalConfig::config.sweep_L3;
  const double up_ratio = GlobalConfig::config.unstack_up_ratio;
  const double offset_y_dis = -BoxSize[2] * up_ratio;
  const double offset_z_dis = -(BoxSize[1] / 2.0 + L2 - L3);

  DualFlangeOffset params;
  params.left.x = -L1;
  params.left.y = offset_y_dis;
  params.left.z = offset_z_dis;

  params.right.x = L1;
  params.right.y = offset_y_dis;
  params.right.z = offset_z_dis;
  calcDualArmPos(T_boxl, T_boxr, T12L, T12R, params, pos);
}

inline void calcSweepPosition3(const Eigen::Matrix4d& T_boxl, 
                               const Eigen::Matrix4d& T_boxr, 
                               const Eigen::Matrix4d& T12L, 
                               const Eigen::Matrix4d& T12R, 
                               CartesianPose pos[2], 
                               std::array<double, 3> BoxSize)
{
  const double up_ratio = GlobalConfig::config.unstack_up_ratio;
  const double L1 = GlobalConfig::config.sweep_L1;
  const double L2 = GlobalConfig::config.sweep_L2;
  const double L3 = GlobalConfig::config.sweep_L3;
  const double L4 = GlobalConfig::config.sweep_L4;
  const double offset_x_dis = L1 - L4;
  const double offset_y_dis = -BoxSize[2] * up_ratio;
  const double offset_z_dis = -(BoxSize[1] / 2.0 + L2 - L3);

  DualFlangeOffset params;
  params.left.x = -offset_x_dis;
  params.left.y = offset_y_dis;
  params.left.z = offset_z_dis;

  params.right.x = offset_x_dis;
  params.right.y = offset_y_dis;
  params.right.z = offset_z_dis;
  calcDualArmPos(T_boxl, T_boxr, T12L, T12R, params, pos);
}


inline void calcSweepPosition4(std::vector<double> sweep_dis, 
                               const Eigen::Matrix4d& T_boxl, 
                               const Eigen::Matrix4d& T_boxr, 
                               const Eigen::Matrix4d& T12L, 
                               const Eigen::Matrix4d& T12R, 
                               CartesianPose pos[2])
{
  DualFlangeOffset params;
  params.left.x = sweep_dis[0];
  params.left.y = sweep_dis[1];
  params.left.z = sweep_dis[2];

  params.right.x = sweep_dis[0];
  params.right.y = sweep_dis[1];
  params.right.z = sweep_dis[2];
  calcDualArmPos(T_boxl, T_boxr, T12L, T12R, params, pos);
}

inline void calcSweepPositionmid(const Eigen::Matrix4d& T_boxl, 
                                 const Eigen::Matrix4d& T_boxr, 
                                 const Eigen::Matrix4d& T12L, 
                                 const Eigen::Matrix4d& T12R, 
                                 CartesianPose pos[2], 
                                 std::array<double, 3> BoxSize)
{
  const double L1 = GlobalConfig::config.sweep_L1;
  const double L2 = 30;
  const double up_ratio = GlobalConfig::config.unstack_up_ratio;
  const double offset_y_dis = -BoxSize[2] * up_ratio;
  const double offset_z_dis = -(BoxSize[1] / 2.0 + L2);

  DualFlangeOffset params;
  params.left.x = -L1;
  params.left.y = offset_y_dis;
  params.left.z = offset_z_dis;

  params.right.x = L1;
  params.right.y = offset_y_dis;
  params.right.z = offset_z_dis;
  calcDualArmPos(T_boxl, T_boxr, T12L, T12R, params, pos);
}

inline void calcPreparation(const Eigen::Matrix4d& T_boxl, 
                            const Eigen::Matrix4d& T_boxr, 
                            const Eigen::Matrix4d& T12L, 
                            const Eigen::Matrix4d& T12R, 
                            CartesianPose pos[2], 
                            std::array<double, 3> BoxSize)
{
  const double L1 = 25;
  const double L2 = 80;
  const double offset_y_dis = -BoxSize[2] * 1.25;
  const double offset_z_dis = -(BoxSize[1] / 2.0 + L2);

  DualFlangeOffset params;
  params.left.x = -L1;
  params.left.y = offset_y_dis;
  params.left.z = offset_z_dis;

  params.right.x = L1;
  params.right.y = offset_y_dis;
  params.right.z = offset_z_dis;
  calcDualArmPos(T_boxl, T_boxr, T12L, T12R, params, pos);
}

inline void calcPreparation2(const Eigen::Matrix4d& T_boxl, 
                             const Eigen::Matrix4d& T_boxr, 
                             const Eigen::Matrix4d& T12L, 
                             const Eigen::Matrix4d& T12R, 
                             CartesianPose pos[2], 
                             std::array<double, 3> BoxSize)
{
  const double L1 = 20;
  const double L2 = 80;
  const double up_ratio = GlobalConfig::config.unstack_up_ratio;
  const double offset_z_dis = -(BoxSize[1] / 2.0 + L2);
  const double offset_y_dis = -BoxSize[2] * up_ratio;

  DualFlangeOffset params;
  params.left.x = -L1;
  params.left.y = offset_y_dis;
  params.left.z = offset_z_dis;

  params.right.x = L1;
  params.right.y = offset_y_dis;
  params.right.z = offset_z_dis;
  calcDualArmPos(T_boxl, T_boxr, T12L, T12R, params, pos);
}

inline void calcPosition0(const Eigen::Matrix4d& T_boxl, 
                          const Eigen::Matrix4d& T_boxr, 
                          const Eigen::Matrix4d& T12L, 
                          const Eigen::Matrix4d& T12R,
                          CartesianPose pos[2], 
                          std::array<double, 3> BoxSize)
{
  const double L1       = GlobalConfig::config.unstack_L1 * 2.5;
  const double offset   = GlobalConfig::config.unstack_modify_arm_angle_dis;
  const double theta    = GlobalConfig::config.unstack_modify_arm_angle * d2r;
  const auto& roll      = GlobalConfig::config.unstack_modify_arm_angle_roll;
  const double offset_y_dis = -BoxSize[2] * 1.3;

  Eigen::Matrix4d T19L = T12L, T19R = T12R;
  T19L(0,3) -= offset;
  T19R(0,3) += offset;
  Eigen::Matrix4d R98L = eulerToMatrix4d(0, 0, 0, theta, 0, -roll[0] * d2r);
  Eigen::Matrix4d R98R = eulerToMatrix4d(0, 0, 0, -theta, 0, roll[1] * d2r);
  Eigen::Matrix4d T13L = T19L * R98L;
  Eigen::Matrix4d T13R = T19R * R98R;

  DualFlangeOffset params;
  params.left.x = -L1;
  params.left.y = offset_y_dis;

  params.right.x = L1;
  params.right.y = offset_y_dis;
  calcDualArmPos(T_boxl, T_boxr, T13L, T13R, params, pos);
}

inline void CompensateClampPoseBoxSize(Eigen::Matrix4d& T12L, 
                                       Eigen::Matrix4d& T12R, 
                                       const std::array<double,3>& BoxSize, 
                                       const std::array<double,3>& teachBoxSize)
{
  const double size_x = 0.5 * (teachBoxSize[0] - BoxSize[0]);
  const double size_z = BoxSize[2] - teachBoxSize[2];

  T12L(0, 3) = T12L(0, 3) + size_x + GlobalConfig::config.box_ratio;
  T12R(0, 3) = T12R(0, 3) - size_x - GlobalConfig::config.box_ratio;

  T12L(1, 3) = T12L(1, 3) + size_z;
  T12R(1, 3) = T12R(1, 3) + size_z;

}

inline void CompensateShovelPoseBoxSize(Eigen::Matrix4d& T12L, 
                                        Eigen::Matrix4d& T12R, 
                                        const std::array<double,3>& BoxSize, 
                                        const std::array<double,3>& teachBoxSize)
{
  const double size_x = 0.5 * (teachBoxSize[0] - BoxSize[0]);
  const double size_z = BoxSize[2] - teachBoxSize[2];

  T12L(0, 3) = T12L(0, 3) + size_x + GlobalConfig::config.box_ratio;
  T12R(0, 3) = T12R(0, 3) - size_x - GlobalConfig::config.box_ratio;

  T12L(1, 3) = T12L(1, 3) + size_z + GlobalConfig::config.up_L;
  T12R(1, 3) = T12R(1, 3) + size_z + GlobalConfig::config.up_L;

  T12L(2, 3) = T12L(2, 3) + GlobalConfig::config.forward_L;
  T12R(2, 3) = T12R(2, 3) + GlobalConfig::config.forward_L;
}

inline void CompensatePushPoseBoxSize(Eigen::Matrix4d& T12L, 
                                      Eigen::Matrix4d& T12R, 
                                      const std::array<double,3>& BoxSize, 
                                      const std::array<double,3>& teachBoxSize)
{
  const double size_x = 0.5 * (teachBoxSize[0] - BoxSize[0]);
  const double size_y = 0.5 * (BoxSize[1] - teachBoxSize[1]);
  const double size_z = 0.5 * (BoxSize[2] - teachBoxSize[2]);

  T12L(0, 3) = T12L(0, 3) + size_x;
  T12R(0, 3) = T12R(0, 3) - size_x;

  T12L(2, 3) = T12L(2, 3) - size_y;
  T12R(2, 3) = T12R(2, 3) - size_y; 
}

inline void calcPositionHug(const Eigen::Matrix4d& T_boxl, 
                          const Eigen::Matrix4d& T_boxr, 
                          const Eigen::Matrix4d& T12L, 
                          const Eigen::Matrix4d& T12R,
                          CartesianPose pos[2], 
                          std::array<double, 3> BoxSize)
{
  const double up_ratio = GlobalConfig::config.unstack_up_ratio;
  //const double offset_y_dis = -BoxSize[2] * up_ratio;
  const double offset_y_dis = -5;
  DualFlangeOffset params;
  params.left.y = offset_y_dis;
  params.right.y = offset_y_dis;
  calcDualArmPos(T_boxl, T_boxr, T12L, T12R, params, pos);
}

inline void calcPositionHugUp(const Eigen::Matrix4d& T_boxl, 
                          const Eigen::Matrix4d& T_boxr, 
                          const Eigen::Matrix4d& T12L, 
                          const Eigen::Matrix4d& T12R,
                          CartesianPose pos[2], 
                          std::array<double, 3> BoxSize)
{
  const double up_ratio = GlobalConfig::config.unstack_up_ratio;
  //const double offset_y_dis = -BoxSize[2] * up_ratio;
  const double offset_y_dis = -90;
  DualFlangeOffset params;
  params.left.y = offset_y_dis;
  params.right.y = offset_y_dis;
  calcDualArmPos(T_boxl, T_boxr, T12L, T12R, params, pos);
}

inline void calcPositionHugOpen(const Eigen::Matrix4d& T_boxl, 
                          const Eigen::Matrix4d& T_boxr, 
                          const Eigen::Matrix4d& T12L, 
                          const Eigen::Matrix4d& T12R,
                          CartesianPose pos[2], 
                          std::array<double, 3> BoxSize)
{
  const double up_ratio = GlobalConfig::config.unstack_up_ratio;

  const double L1 = 50;
  DualFlangeOffset params;
  params.left.x = -L1;
  params.right.x = L1;
  calcDualArmPos(T_boxl, T_boxr, T12L, T12R, params, pos);
}
