#pragma once
#include <array>
#include <vector>
#include <unistd.h>

#include "tianji_robot.h"
#include "robot_control.h"
#include "../common_code/auxiliary_tools.h"

class TianjiRobot{
  private:
    std::unique_ptr<RobotInterface> robot_tianji_;

  public:
    TianjiRobot();

    ~TianjiRobot();

    void init();

    std::array<int, 2> get_arm_state();

    bool check_arm_state();

    bool action_cancel();

    DUL_JointPos action_get_current_joint(bool log);

    DUL_CartesianPos action_get_current_pose(bool log);

    bool action_zero_pose();

    bool action_close_pose(int left_or_right);

    bool action_safe_pose(int left_or_right, int arm_config);

    int action_clamp(std::vector<std::vector<double>> &target_boxpose2Camera, 
                     std::array<double, 3> BoxSize, std::array<double, 3> teachBoxSize, 
                     double velocity_input[2], double acceleration_input[2]);

    int action_switch_mode(int mode, int type);

    ExecuteDetail action_teach(std::vector<std::vector<double>> &current_boxpose2Camera);

    bool action_preshovel(int arm_config);

    int action_shovel_grip(int left_or_right, int mode);

    int action_shovel(std::vector<std::vector<double>> &target_boxpose2Camera, 
                      std::array<double, 3> BoxSize, std::array<double, 3> teachBoxSize, 
                      double velocity_input[2], double acceleration_input[2]);

    int action_adjust(std::vector<std::vector<double>> &current_boxpose2Camera, 
                      std::vector<std::vector<double>> &target_boxpose2Camera, 
                      std::array<double, 3> BoxSize, std::array<double, 3> teachBoxSize, 
                      double velocity_input[2], double acceleration_input[2], 
                      int adjust_mode, int arm_config);

    int action_place(double velocity_input[2], double acceleration_input[2], 
                     int place_mode);

    int action_tiny_adjust(std::vector<std::vector<double>> &current_boxpose2Camera,
                           std::vector<std::vector<double>> &target_boxpose2Camera, 
                           std::array<double, 3> BoxSize, std::array<double, 3> teachBoxSize, 
                           double velocity_input[2], double acceleration_input[2]);
    
    int action_push(std::vector<std::vector<double>> & current_boxpose2Camera, 
                    std::vector<std::vector<double>> & target_boxpose2Camera, 
                    std::array<double, 3> BoxSize, std::array<double, 3> teachBoxSize, 
                    double velocity_input[2], double acceleration_input[2], 
                    int usehand, int arm_config);

    bool action_presweep();

    int action_sweep(std::vector<std::vector<double>> &current_boxpose2Camera, 
                     std::vector<std::vector<double>> &current_flangepose2Base, 
                     std::array<double, 3> BoxSize, std::array<double, 3> teachBoxSize, 
                     double velocity_input[2], double acceleration_input[2], 
                     int usehand, int arm_config, int model);

    int action_sweep_push(std::vector<std::vector<double>> &current_boxpose2Camera, 
                          std::array<double, 3> BoxSize, std::array<double, 3> teachBoxSize, 
                          double velocity_input[2], double acceleration_input[2], 
                          std::vector<double> sweep_dis, int arm_config);

    int action_sweep_push_bottom(std::vector<std::vector<double>> &current_boxpose2Camera, 
                                 std::array<double, 3> BoxSize, 
                                 std::array<double, 3> teachBoxSize, 
                                 double velocity_input[2], double acceleration_input[2], 
                                 std::vector<double> sweep_dis, int arm_config);
    int action_sweep_hug_tightly(std::vector<std::vector<double>> &current_boxpose2Camera, 
                                   std::array<double, 3> BoxSize, 
                                   std::array<double, 3> teachBoxSize, 
                                   double velocity_input[2], double acceleration_input[2], 
                                   int left_or_right); 
                                      
    int action_sweep_shovel(std::vector<std::vector<double>> &current_boxpose2Camera, 
                            std::array<double, 3> BoxSize, std::array<double, 3> teachBoxSize, 
                            double velocity_input[2], double acceleration_input[2], 
                            int left_or_right);
    
    int action_sweep_shovel_bottom(std::vector<std::vector<double>> &current_boxpose2Camera, 
                                   std::array<double, 3> BoxSize, 
                                   std::array<double, 3> teachBoxSize, 
                                   double velocity_input[2], double acceleration_input[2], 
                                   int left_or_right);
    
    int action_sweep_shovel_direct(std::vector<std::vector<double>> &current_boxpose2Camera, 
                                   std::array<double, 3> BoxSize, 
                                   std::array<double, 3> teachBoxSize, 
                                   double velocity_input[2], double acceleration_input[2], 
                                   int left_or_right);
    
    int action_conveyor_push(std::vector<std::vector<double>> &current_boxpose2Camera, 
                             std::array<double, 3> BoxSize, 
                             std::array<double, 3> teachBoxSize, 
                             double velocity_input[2], double acceleration_input[2], 
                             std::vector<double> sweep_dis);
    
    int action_conveyor_shovel(std::vector<std::vector<double>> &current_boxpose2Camera, 
                               std::array<double, 3> BoxSize, 
                               std::array<double, 3> teachBoxSize, 
                               double velocity_input[2], double acceleration_input[2], 
                               int left_or_right);
    
    tianjiArmPose get_arm_pose();

    void compare_poses(const DUL_CartesianPos &cur, const DUL_CartesianPos &tar);

    void compare_pose(const CartesianPos &cur, const CartesianPos &tar);

    bool MoveJ(ArmType arm_type, DUL_JointPos &pos, double velocity, OptParams opt, 
               std::string output);

    bool MoveL(ArmType arm_type, DUL_CartesianPos &pos, double velocity, OptParams opt, 
               std::string output);
};
