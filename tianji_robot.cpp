
#include "tianji_robot.h"
#include "FxRobot.h"
#include "HCRobot.h"
#include "IPv4Parser.h"
#include "MarvinSDK.h"
#include "unistd.h"
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <dlfcn.h>
#include <filesystem>
#include <iostream>
#include <libgen.h>
#include <memory>
#include <optional>
#include <regex>
#include <thread>
#include <chrono>
#include <cstdlib>

// --- 单臂接口（临时实现）---
std::vector<JointPos> tianji_robot::MoveJ(const JointPos &targetPos, double vel,
                                          const OptParams &opt) {
  return std::vector<JointPos>();
};
std::vector<CartesianPos> tianji_robot::MoveL(const CartesianPos &targetPos,
                                              double vel,
                                              const OptParams &opt) {
  return std::vector<CartesianPos>();
};

// Servo 连续轨迹
bool tianji_robot::Servo_MoveJ(const std::vector<JointPos> &targetPos,
                               double vel, const OptParams &opt) {
  return true;
};
bool tianji_robot::Servo_MoveL(const std::vector<CartesianPos> &targetPos,
                               double vel, const OptParams &opt) {
  return true;
};

// 获取状态
bool tianji_robot::getActJoint(JointPos &pos, const OptParams &opt) {
  return true;
};
bool tianji_robot::getActPos(CartesianPos &pos, const ToolParam &tool,
                             const OptParams &opt) {
  return true;
};
bool tianji_robot::getActJointTorque(Torque &torque, const OptParams &opt) {
  return true;
};
bool tianji_robot::getActCartForce(Torque &force, const OptParams &opt) {
  return true;
};

// 正逆解
bool tianji_robot::ForwardKine(const JointPos &targetPos, const ToolParam &tool,
                               CartesianPos &pos, const OptParams &opt) {
  return true;
};
bool tianji_robot::InverseKine(const CartesianPos &targetPos,
                               const JointPos &q0, const ToolParam &tool,
                               JointPos &q, const OptParams &opt) {
  return true;
};

// 错误码
int tianji_robot::GetErrorID(const OptParams &opt) { return 0; };

auto print_matrix = [](auto *mat, size_t rows, size_t cols,
                       const char *name = "", int precision = 2) {
  if (name[0] != '\0')
    printf("%s=\n", name);
  for (size_t i = 0; i < rows; ++i) {
    printf("%s[", i == 0 ? "[" : " ");
    for (size_t j = 0; j < cols; ++j) {
      printf("%.*lf%s", precision, mat[i][j], j < cols - 1 ? "," : "");
    }
    printf("]%s\n", i < rows - 1 ? "," : "]");
  }
};

// 6x6 高斯-约旦，解 A*x = b
bool tianji_robot::Solve6x6_GaussJordan(const double A[6][6], const double b[6],
                                        double x[6]) {
  double M[6][7]; // 增广矩阵 6x7
  for (int i = 0; i < 6; ++i) {
    for (int j = 0; j < 6; ++j) {
      M[i][j] = A[i][j];
    }
    M[i][6] = b[i];
  }

  const double EPS = 1e-12;
  for (int col = 0; col < 6; ++col) {
    // 选主元（部分主元）
    int pivot_row = col;
    double max_abs = std::fabs(M[col][col]);
    for (int r = col + 1; r < 6; ++r) {
      double v = std::fabs(M[r][col]);
      if (v > max_abs) {
        max_abs = v;
        pivot_row = r;
      }
    }
    if (max_abs < EPS)
      return false;
    if (pivot_row != col) {
      for (int c = 0; c < 7; ++c) {
        std::swap(M[col][c], M[pivot_row][c]);
      }
    }
    // 主元行归一化
    double pivot = M[col][col];
    for (int c = col; c < 7; ++c) {
      M[col][c] /= pivot;
    }
    // 对其它行消元
    for (int r = 0; r < 6; ++r) {
      if (r == col)
        continue;
      double factor = M[r][col];
      if (std::fabs(factor) < 1e-18)
        continue;
      for (int c = col; c < 7; ++c) {
        M[r][c] -= factor * M[col][c];
      }
    }
  }
  for (int i = 0; i < 6; ++i) {
    x[i] = M[i][6];
  }
  return true;
}

// torque(7) -> wrench(6)
// wrench = (J*J^T)^(-1) * (J*tau)

bool tianji_robot::JointsTorque2Wrench(const double J[6][7],
                                       const double tau[7], double wrench[6]) {
  double JJt[6][6];
  double rhs[6];
  // JJt = J * J^T
  for (int i = 0; i < 6; ++i) {

    for (int j = 0; j < 6; ++j) {
      double s = 0.0;
      for (int k = 0; k < 7; ++k) {
        s += J[i][k] * J[j][k];
      }
      JJt[i][j] = s;
    }
  }
  // rhs = J * tau
  for (int i = 0; i < 6; ++i) {
    double s = 0.0;
    for (int k = 0; k < 7; ++k) {
      s += J[i][k] * tau[k];
    }
    rhs[i] = s;
  }
  // 解线性方程

  return Solve6x6_GaussJordan(JJt, rhs, wrench);
}

Eigen::Matrix4d poseToHomogeneous(double x, double y, double z, double yaw_deg,
                                  double pitch_deg, double roll_deg) {
  // 转换为弧度
  double yaw = yaw_deg * M_PI / 180.0;
  double pitch = pitch_deg * M_PI / 180.0;
  double roll = roll_deg * M_PI / 180.0;

  // 使用 Eigen::AngleAxis 构造旋转（ZYX 顺序）
  Eigen::Quaterniond q = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
                         Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
                         Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());

  Eigen::Matrix3d R = q.toRotationMatrix();

  // 构建齐次变换矩阵
  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  T.block<3, 3>(0, 0) = R;
  T(0, 3) = x;
  T(1, 3) = y;
  T(2, 3) = z;

  return T;
}
std::string getLibraryPath() {
  Dl_info dl_info;
  if (dladdr((void *)getLibraryPath, &dl_info)) {
    return std::filesystem::path(dl_info.dli_fname).parent_path().string();
  }
  throw std::runtime_error("Cannot determine library path");
}

////////////////////////////////////////////////////////////////
std::vector<double> parseCommaSeparatedDoubles(const std::string &s) {
  std::vector<double> result;
  // std::regex numPattern(R"(-?\d+)");
  std::regex numPattern(R"(-?\d*\.?\d+)");
  auto begin = std::sregex_iterator(s.begin(), s.end(), numPattern);
  auto end = std::sregex_iterator();

  for (auto it = begin; it != end; ++it) {
    result.push_back(std::stod(it->str()));
  }
  return result;
}

std::optional<DUL_JointPos>
parseRefJointFromConfig(const std::string &configStr) {
  std::cout << "start anas opt refjoint" << std::endl;
  std::cout << configStr << std::endl;
  if (configStr.empty()) {
    std::cout << "configStr is empty" << std::endl;
    return std::nullopt;
  }

  // 去除首尾空白
  auto start = configStr.find_first_not_of(" \t\r\n");
  if (start == std::string::npos) {
    std::cout << "-----npos-----" << std::endl;
    return std::nullopt;
  }
  auto end = configStr.find_last_not_of(" \t\r\n");
  std::string trimmed = configStr.substr(start, end - start + 1);

  // 严格匹配 [side][Refjoint][[left_arr],[right_arr]] 格式
  // 注意：第三个部分需为 [[...],[...]] 结构，正则捕获两个内部数组内容
  std::regex pattern(
      R"(\[(left|right|dul)\]\[Refjoint\]\[\[([^\]]+)\],\[([^\]]+)\]\])",
      std::regex_constants::icase);
  std::smatch matches;
  if (!std::regex_search(trimmed, matches, pattern)) {
    std::cout << "非 Refjoint 格式，静默失败" << std::endl;
    return std::nullopt; // 非 Refjoint 格式，静默失败
  }

  std::string side = matches[1].str();
  std::transform(side.begin(), side.end(), side.begin(), ::tolower);

  DUL_JointPos result;
  bool hasLeft = false, hasRight = false;

  if (side == "dul" || side == "left") {
    result.left.q = parseCommaSeparatedDoubles(matches[2].str());
    hasLeft = true;
  }
  if (side == "dul" || side == "right") {
    result.right.q = parseCommaSeparatedDoubles(matches[3].str());
    hasRight = true;
  }

  // 仅当至少解析出一个有效手臂数据时返回
  if (hasLeft || hasRight) {
    return result;
  }
  std::cout << "data is nullopt" << std::endl;
  return std::nullopt;
}

std::optional<ArmConfig> parseArmConfig(const std::string &configStr) {
  // 先判断是否“看起来像”有效输入
  if (configStr.empty()) {
    return std::nullopt;
  }

  // 去掉首尾空白（可选但推荐）
  auto start = configStr.find_first_not_of(" \t\r\n");
  if (start == std::string::npos) {
    return std::nullopt; // 全是空白
  }
  auto end = configStr.find_last_not_of(" \t\r\n");
  std::string trimmed = configStr.substr(start, end - start + 1);

  // 正则匹配（允许前后有任意字符）
  std::regex pattern(R"(\[(left|right|dul)\]\[(zsp|force)\]\[([^\]]*)\])",
                     std::regex_constants::icase);
  std::smatch matches;

  if (!std::regex_search(trimmed, matches, pattern)) {
    return std::nullopt; // 不匹配，不报错
  }

  ArmConfig cfg;
  cfg.side = matches[1].str();
  cfg.mode = matches[2].str();

  std::transform(cfg.side.begin(), cfg.side.end(), cfg.side.begin(), ::tolower);
  std::transform(cfg.mode.begin(), cfg.mode.end(), cfg.mode.begin(), ::tolower);

  cfg.values = parseCommaSeparatedDoubles(matches[3].str());
  return cfg;
}
/////////////////////////////////////////////////////////////////

bool tianji_robot::Init_Robot() {
  // 如果已经初始化过，直接返回
  if (m_initialized) {
    return true;
  }
  OnLogOff();
  OnLocalLogOff();
  FX_INT32L TYPE[2];
  FX_DOUBLE GRV[2][3];
  FX_DOUBLE DH[2][8][4];
  FX_DOUBLE PNVA[2][7][4];
  FX_DOUBLE BD[2][4][3];

  FX_DOUBLE Mass[2][7];
  FX_DOUBLE MCP[2][7][3];
  FX_DOUBLE I[2][7][6];
  std::string libDir = getLibraryPath();
  std::string projectRoot =
      std::filesystem::path(libDir).parent_path().string();
  std::string cfgPath =
      std::filesystem::path(projectRoot) / "config" / "ccs_m6_40.MvKDCfg";
  cfgPath = std::string(getenv("HOME")) + "/Programs/AGIInterface/Config/ccs_m6_40.MvKDCfg";
  if (LOADMvCfg((char *)cfgPath.c_str(), TYPE, GRV, DH, PNVA, BD, Mass, MCP,
                I) == FX_TRUE) {
    printf("Robot Load CFG Success\n");
  } else {
    printf("Robot Load CFG Error\n");
  }
  printf("------------------------------\n");

  // 初始化运动学参数
  printf("A arm\n");
  if (FX_Robot_Init_Type(0, TYPE[0]) == FX_FALSE) {
    printf("Robot Init Type Error\n");
  } else {
    printf("Robot Init Type Success\n");
  }

  if (FX_Robot_Init_Kine(0, DH[0]) == FX_FALSE) {
    printf("Robot Init DH Parameters Error\n");
  } else {
    printf("Robot Init DH Parameters Success\n");
  }

  if (FX_Robot_Init_Lmt(0, PNVA[0], BD[0]) == FX_FALSE) {
    printf("Robot Init Limit Parameters Error\n");
  } else {
    printf("Robot Init Limit Parameters Success\n");
  }

  printf("B arm\n");
  if (FX_Robot_Init_Type(1, TYPE[1]) == FX_FALSE) {
    printf("Robot Init Type Error\n");
  } else {
    printf("Robot Init Type Success\n");
  }

  if (FX_Robot_Init_Kine(1, DH[1]) == FX_FALSE) {
    printf("Robot Init DH Parameters Error\n");
  } else {
    printf("Robot Init DH Parameters Success\n");
  }

  if (FX_Robot_Init_Lmt(1, PNVA[1], BD[1]) == FX_FALSE) {
    printf("Robot Init Limit Parameters Error\n");
  } else {
    printf("Robot Init Limit Parameters Success\n");
  }
  printf("------------------------------\n");

  OnClearSet();
  OnClearErr_A();
  OnClearErr_B();
  OnSetSend();
  usleep(10000);

  // OnClearSet();
  // OnClearErr_A();
  // OnClearErr_B();
  // OnSetSend();
  // double K[7] = {2,2,2,1.6,1,1,1};//预设参考。
  // double D[7] = {0.4,0.4,0.4,0.4,0.4,0.4,0.4};//预设参考。

  // OnClearSet();
  // OnSetJointKD_A(K, D) ;
  // OnSetJointKD_B(K, D) ;
  // OnSetSend();

  OnClearSet();
  OnSetJointLmt_A(80, 80);
  OnSetJointLmt_B(80, 80);
  OnSetSend();
  usleep(30000);
  
  // OnClearSet();
  // OnSetTargetState_A(1);
  // OnSetTargetState_B(1);
  // OnSetSend();

  // OnClearSet();
  // OnSetImpType_A(1) ;//type = 1 关节阻抗;type = 2 坐标阻抗;type = 3 力控
  // OnSetImpType_B(1) ;//type = 1 关节阻抗;type = 2 坐标阻抗;type = 3 力控
  // OnSetSend();

  m_initialized = true;
  return true;
}
// 上使能并切到位置模式（1）；返回是否成功进入位置模式
bool tianji_robot::ensureEnabled() {
  DCSS dcss;
  // SDK 文档：连上后小睡半秒再清错；急停后必须先 Disable 复位，再设位置模式
  usleep(500000);

  // 已经处于位置模式就不要再去 Disable（否则会把已使能的臂关掉）
  // 注意：这里不能发空帧(OnClearSet+OnSetSend)，空帧会让后续的关节点指令失效
  OnGetBuf(&dcss);
  if (dcss.m_State[0].m_CurState == 1 && dcss.m_State[1].m_CurState == 1)
    return true;

  long ea[7] = {0}, eb[7] = {0};
  OnGetServoErr_A(ea);
  OnGetServoErr_B(eb);

  OnClearSet();
  OnClearErr_A();
  OnClearErr_B();
  OnSetSend();
  usleep(300000);

  Disable('A');
  Disable('B');
  usleep(500000);

  OnClearSet();
  OnSetTargetState_A(1);
  OnSetTargetState_B(1);
  OnSetSend();

  for (int i = 0; i < 25; ++i) {
    usleep(200000);
    OnGetBuf(&dcss);   // 同样不能发空帧
    if (dcss.m_State[0].m_CurState == 1 && dcss.m_State[1].m_CurState == 1)
      return true;
  }
  std::cerr << "[Robot] enable failed: A.CurState=" << dcss.m_State[0].m_CurState
            << ", B.CurState=" << dcss.m_State[1].m_CurState << std::endl;
  return false;
}

bool tianji_robot::connect(const std::string &ip) {
  unsigned char ip1, ip2, ip3, ip4;
  if (!ParseIPv4(ip, ip1, ip2, ip3, ip4)) {
    std::cerr << "Invalid IP address" << std::endl;
    return false;
  }
  if (!OnLinkTo(ip1, ip2, ip3, ip4)) {
    std::cerr << "Failed to connect to robot" << std::endl;
    return false;
  }

  Init_Robot();
  if (!ensureEnabled()) {
    std::cerr << "[Robot] 机械臂使能失败（检查急停已复位、控制柜上电）" << std::endl;
  }
  return true;
};
bool tianji_robot::disconnect() { return OnRelease(); };

bool tianji_robot::ForwardKineDUL(const DUL_JointPos &targetPos,
                                  const DUL_ToolParam &tool,
                                  DUL_CartesianPos &pos, const OptParams &opt) {

  FX_DOUBLE jv_left[7] = {targetPos.left.q[0], targetPos.left.q[1],
                          targetPos.left.q[2], targetPos.left.q[3],
                          targetPos.left.q[4], targetPos.left.q[5],
                          targetPos.left.q[6]};
  FX_DOUBLE jv_right[7] = {targetPos.right.q[0], targetPos.right.q[1],
                           targetPos.right.q[2], targetPos.right.q[3],
                           targetPos.right.q[4], targetPos.right.q[5],
                           targetPos.right.q[6]};
  Matrix4 kine_pg_left;
  Matrix4 kine_pg_right;
  Matrix4 tool_mat_left;
  Matrix4 tool_mat_right;
  FX_DOUBLE left_tool[6] = {tool.left.tool.x,  tool.left.tool.y,
                            tool.left.tool.z,  tool.left.tool.rx,
                            tool.left.tool.ry, tool.left.tool.rz};
  FX_DOUBLE right_tool[6] = {tool.right.tool.x,  tool.right.tool.y,
                             tool.right.tool.z,  tool.right.tool.rx,
                             tool.right.tool.ry, tool.right.tool.rz};
  // 设置工具坐标系
  FX_XYZABC2Matrix4DEG(left_tool, tool_mat_left);
  FX_XYZABC2Matrix4DEG(right_tool, tool_mat_right);

  if (FX_Robot_Tool_Set(0, tool_mat_left) == FX_FALSE) {
    printf("Robot Set Tool Error\n");
    return false;
  } else {
    printf("Robot Set Tool Success\n");
  }
  if (FX_Robot_Kine_FK(0, jv_left, kine_pg_left) == FX_FALSE ||
      FX_Robot_Kine_FK(1, jv_right, kine_pg_right) == FX_FALSE) {
    // printf("jv_left : %f %f %f %f %f %f %f\n", jv_left[0], jv_left[1],
    // jv_left[2], jv_left[3], jv_left[4], jv_left[5], jv_left[6]);
    // printf("jv_right : %f %f %f %f %f %f %f\n", jv_right[0], jv_right[1],
    // jv_right[2], jv_right[3], jv_right[4], jv_right[5], jv_right[6]);
    // print_matrix(kine_pg_right,4,4,"kine_pg_right");
    return false;
  } else {
    printf("Robot Forward Kinematics Success\n");
  }
  Vect6 xyzabc_left = {0};
  Vect6 xyzabc_right = {0};

  if (FX_Matrix42XYZABCDEG(kine_pg_left, xyzabc_left) == FX_FALSE ||
      FX_Matrix42XYZABCDEG(kine_pg_right, xyzabc_right) == FX_FALSE) {
    printf("matrix to xyzabc failed.");
    return false;
  } else {
    Eigen::Matrix4d kine_pg_left_eigen;
    Eigen::Matrix4d kine_pg_right_eigen;
    for (int i = 0; i < 4; i++) {
      for (int j = 0; j < 4; j++) {
        kine_pg_left_eigen(i, j) = kine_pg_left[i][j];
        kine_pg_right_eigen(i, j) = kine_pg_right[i][j];
      }
    }
    // kine_pg_left_eigen  = Eigen::Map<Eigen::Matrix4d>(kine_pg_left[0]);
    // kine_pg_right_eigen = Eigen::Map<Eigen::Matrix4d>(kine_pg_right[0]);
    Eigen::Vector3d position_left = kine_pg_left_eigen.block<3, 1>(0, 3);
    Eigen::Vector3d position_right = kine_pg_right_eigen.block<3, 1>(0, 3);
    Eigen::Matrix3d rotation_left = kine_pg_left_eigen.block<3, 3>(0, 0);
    Eigen::Matrix3d rotation_right = kine_pg_right_eigen.block<3, 3>(0, 0);
    Eigen::Vector3d left_rpy_zyx =
        rotation_left.eulerAngles(2, 1, 0); // Z=2, Y=1, X=0
    Eigen::Vector3d right_rpy_zyx =
        rotation_right.eulerAngles(2, 1, 0); // Z=2, Y=1, X=0

    // 转换为度
    left_rpy_zyx = left_rpy_zyx * (180.0 / M_PI);
    right_rpy_zyx = right_rpy_zyx * (180.0 / M_PI);
    // 更新输出结构体
    // if (opt.config == "1") {
    //   std::cout << "补偿后: " << std::endl;
    // } else if (opt.config == "2") {
    //   std::cout << "未补偿: " << std::endl;
    // }

    // std::cout << "left position(eigen): " << position_left[0] / 1000 << ","
    //           << position_left[1] / 1000 << "," << position_left[2] / 1000
    //           << "," << left_rpy_zyx[2] << "," << left_rpy_zyx[1] << ","
    //           << left_rpy_zyx[0] << std::endl;
    // std::cout << "right position(eigen): " << position_right[0] / 1000 << ","
    //           << position_right[1] / 1000 << "," << position_right[2] / 1000
    //           << "," << right_rpy_zyx[2] << "," << right_rpy_zyx[1] << ","
    //           << right_rpy_zyx[0] << std::endl;

    pos.left.x = xyzabc_left[0];
    pos.left.y = xyzabc_left[1];
    pos.left.z = xyzabc_left[2];
    pos.left.rx = xyzabc_left[3];
    pos.left.ry = xyzabc_left[4];
    pos.left.rz = xyzabc_left[5];
    pos.right.x = xyzabc_right[0];
    pos.right.y = xyzabc_right[1];
    pos.right.z = xyzabc_right[2];
    pos.right.rx = xyzabc_right[3];
    pos.right.ry = xyzabc_right[4];
    pos.right.rz = xyzabc_right[5];
    // std::cout
    // << "Left: x=" << pos.left.x << ", y=" << pos.left.y << ", z=" <<
    // pos.left.z
    // << ", rx=" << pos.left.rx << ", ry=" << pos.left.ry << ", rz=\n" <<
    // pos.left.rz
    // << " | Right: x=" << pos.right.x << ", y=" << pos.right.y << ", z=" <<
    // pos.right.z
    // << ", rx=" << pos.right.rx << ", ry=" << pos.right.ry << ", rz=" <<
    // pos.right.rz
    // << std::endl;

    return true;
  }
  printf("------------------------------\n");
}

bool tianji_robot::InverseKineDUL(const DUL_CartesianPos &Targetpos,
                                  const DUL_JointPos &q0,
                                  const DUL_ToolParam &tool, DUL_JointPos &q,
                                  const OptParams &opt) {
  ////////////////////导入运动学参数
  FX_INT32L TYPE[2];
  FX_DOUBLE GRV[2][3];
  FX_DOUBLE DH[2][8][4];
  FX_DOUBLE PNVA[2][7][4];
  FX_DOUBLE BD[2][4][3];

  FX_DOUBLE Mass[2][7];
  FX_DOUBLE MCP[2][7][3];
  FX_DOUBLE I[2][7][6];
  std::string libDir = getLibraryPath();
  std::string projectRoot =
      std::filesystem::path(libDir).parent_path().string();
  std::string cfgPath =
      std::filesystem::path(projectRoot) / "config" / "ccs_m6_40.MvKDCfg";
  cfgPath = std::string(getenv("HOME")) + "/Programs/AGIInterface/Config/ccs_m6_40.MvKDCfg";
  if (LOADMvCfg((char *)cfgPath.c_str(), TYPE, GRV, DH, PNVA, BD, Mass, MCP,
                I) == FX_TRUE) {
    printf("Robot Load CFG Success\n");
  } else {
    printf("Robot Load CFG Error\n");
  }
  printf("A arm\n");
  if (FX_Robot_Init_Type(0, TYPE[0]) == FX_FALSE) {
    printf("Init Type Error\n");
  } else {
    printf("Init Type Success\n");
  }

  if (FX_Robot_Init_Kine(0, DH[0]) == FX_FALSE) {
    printf("nit DH Parameters Error\n");
  } else {
    printf("Init DH Parameters Success\n");
  }

  if (FX_Robot_Init_Lmt(0, PNVA[0], BD[0]) == FX_FALSE) {
    printf("Init Limit Parameters Error\n");
  } else {
    printf("Init Limit Parameters Success\n");
  }

  printf("B arm\n");
  if (FX_Robot_Init_Type(1, TYPE[1]) == FX_FALSE) {
    printf("Robot Init Type Error\n");
  } else {
    printf("Robot Init Type Success\n");
  }

  if (FX_Robot_Init_Kine(1, DH[1]) == FX_FALSE) {
    printf("Robot Init DH Parameters Error\n");
  } else {
    printf("Robot Init DH Parameters Success\n");
  }

  if (FX_Robot_Init_Lmt(1, PNVA[1], BD[1]) == FX_FALSE) {
    printf("Robot Init Limit Parameters Error\n");
  } else {
    printf("Robot Init Limit Parameters Success\n");
  }

  FX_INT32L i = 0;
  FX_INT32L j = 0;
  FX_DOUBLE jv[7] = {q0.left.q[0], q0.left.q[1], q0.left.q[2], q0.left.q[3],
                     q0.left.q[4], q0.left.q[5], q0.left.q[6]};
  FX_DOUBLE jv1[7] = {q0.right.q[0], q0.right.q[1], q0.right.q[2],
                      q0.right.q[3], q0.right.q[4], q0.right.q[5],
                      q0.right.q[6]};

  Vect6 xyzabc_left = {0};
  Vect6 xyzabc_right = {0};
  Matrix4 kine_mat_left;
  Matrix4 kine_mat_right;
  xyzabc_left[0] = Targetpos.left.x;
  xyzabc_left[1] = Targetpos.left.y;
  xyzabc_left[2] = Targetpos.left.z;
  xyzabc_left[3] = Targetpos.left.rx;
  xyzabc_left[4] = Targetpos.left.ry;
  xyzabc_left[5] = Targetpos.left.rz;
  xyzabc_right[0] = Targetpos.right.x;
  xyzabc_right[1] = Targetpos.right.y;
  xyzabc_right[2] = Targetpos.right.z;
  xyzabc_right[3] = Targetpos.right.rx;
  xyzabc_right[4] = Targetpos.right.ry;
  xyzabc_right[5] = Targetpos.right.rz;
  FX_XYZABC2Matrix4DEG(xyzabc_left, kine_mat_left);
  FX_XYZABC2Matrix4DEG(xyzabc_right, kine_mat_right);
  // printf("Targetpos left : %f %f %f %f %f %f\n", Targetpos.left.x,
  // Targetpos.left.y, Targetpos.left.z, Targetpos.left.rx, Targetpos.left.ry,
  // Targetpos.left.rz); printf("Targetpos right : %f %f %f %f %f %f\n",
  // Targetpos.right.x, Targetpos.right.y, Targetpos.right.z,
  // Targetpos.right.rx, Targetpos.right.ry, Targetpos.right.rz);
  // printf("kine_mat_left\n");
  // print_matrix(kine_mat_left,4,4,"kine_mat_left",6);
  // printf("kine_mat_right\n");
  // print_matrix(kine_mat_right,4,4,"kine_mat_right",6);

  // Eigen::Matrix4d T_left  = poseToHomogeneous(Targetpos.left.x
  // ,Targetpos.left.y, Targetpos.left.z, Targetpos.left.rz, Targetpos.left.ry,
  // Targetpos.left.rx); std::cout << "Left homogeneous matrix:\n" << T_left <<
  // "\n\n"; Eigen::Matrix4d T_right  = poseToHomogeneous(Targetpos.right.x
  // ,Targetpos.right.y, Targetpos.right.z, Targetpos.right.rz,
  // Targetpos.right.ry, Targetpos.right.rx); std::cout << "Right homogeneous
  // matrix:\n" << T_right << "\n";

  FX_InvKineSolvePara sp, sp1;
  FX_DOUBLE jv_benchmark_A[7] = {q0.left.q[0], q0.left.q[1], q0.left.q[2],
                                 q0.left.q[3], q0.left.q[4], q0.left.q[5],
                                 q0.left.q[6]};
  Matrix4 kine_pg_bm_A;
  Matrix3 nsp_bm_A;
  // std::cout << "jv_benchmark_A: " << jv_benchmark_A[0] << " " <<
  // jv_benchmark_A[1] << " " << jv_benchmark_A[2] << " " << jv_benchmark_A[3]
  // << " " << jv_benchmark_A[4] << " " << jv_benchmark_A[5] << " " <<
  // jv_benchmark_A[6] << "\n";
  FX_DOUBLE jv_benchmark_B[7] = {q0.right.q[0], q0.right.q[1], q0.right.q[2],
                                 q0.right.q[3], q0.right.q[4], q0.right.q[5],
                                 q0.right.q[6]};
  Matrix4 kine_pg_bm_B;
  Matrix3 nsp_bm_B;
  // std::cout << "jv_benchmark_B:" << jv_benchmark_B[0] << " " <<
  // jv_benchmark_B[1] << " " << jv_benchmark_B[2] << " " << jv_benchmark_B[3]
  // << " " << jv_benchmark_B[4] << " " << jv_benchmark_B[5] << " " <<
  // jv_benchmark_B[6] << std::endl;
  ////////////////////////计算逆运动学
  auto cfgOpt = parseArmConfig(opt.config);
  if (cfgOpt) {

    const ArmConfig &cfg = *cfgOpt;
    std::cout << "Parsed config - Side: " << cfg.side << ", Mode: " << cfg.mode
              << ", Values: ";
    for (int v : cfg.values) {
      std::cout << v << " ";
    }
    std::cout << std::endl;
    if (cfg.side == "left") {
      std::cout << "left" << std::endl;
      if (FX_Robot_Kine_FK_NSP(0, jv_benchmark_A, kine_pg_bm_A, nsp_bm_A) ==
          FX_FALSE)
        printf("LEFT_FK_NSP Error\n");
      sp.m_Input_IK_ZSPType = 1;
      sp.m_Input_IK_ZSPPara[0] = nsp_bm_A[0][0];
      sp.m_Input_IK_ZSPPara[1] = nsp_bm_A[1][0];
      sp.m_Input_IK_ZSPPara[2] = nsp_bm_A[2][0];
      // sp.m_Input_ZSP_Angle = cfg.values[0];
    } else if (cfg.side == "right") {
      std::cout << "right" << std::endl;
      if (FX_Robot_Kine_FK_NSP(1, jv_benchmark_B, kine_pg_bm_B, nsp_bm_B) ==
          FX_FALSE)
        printf("RIGHT_FK_NSP Error\n");
      sp1.m_Input_IK_ZSPType = 1;
      sp1.m_Input_IK_ZSPPara[0] = nsp_bm_B[0][0];
      sp1.m_Input_IK_ZSPPara[1] = nsp_bm_B[1][0];
      sp1.m_Input_IK_ZSPPara[2] = nsp_bm_B[2][0];
      // sp1.m_Input_ZSP_Angle = cfg.values[0];
    } else if (cfg.side == "dul") {
      std::cout << "DUL" << std::endl;
      if (FX_Robot_Kine_FK_NSP(0, jv_benchmark_A, kine_pg_bm_A, nsp_bm_A) ==
          FX_FALSE)
        printf("LEFT_FK_NSP Error\n");
      print_matrix(nsp_bm_A, 3, 3, "nsp_bm_A=", 6);
      sp.m_Input_IK_ZSPType = 1;
      sp.m_Input_IK_ZSPPara[0] = nsp_bm_A[0][0];
      sp.m_Input_IK_ZSPPara[1] = nsp_bm_A[1][0];
      sp.m_Input_IK_ZSPPara[2] = nsp_bm_A[2][0];
      // sp.m_Input_ZSP_Angle = cfg.values[0];

      if (FX_Robot_Kine_FK_NSP(1, jv_benchmark_B, kine_pg_bm_B, nsp_bm_B) ==
          FX_FALSE)
        printf("RIGHT_FK_NSP Error\n");
      print_matrix(nsp_bm_B, 3, 3, "nsp_bm_B=", 6);
      sp1.m_Input_IK_ZSPType = 1;
      sp1.m_Input_IK_ZSPPara[0] = nsp_bm_B[0][0];
      sp1.m_Input_IK_ZSPPara[1] = nsp_bm_B[1][0];
      sp1.m_Input_IK_ZSPPara[2] = nsp_bm_B[2][0];
      // sp1.m_Input_ZSP_Angle = cfg.values[1];
    } else {
      // 配置无效：只打印警告，不执行任何 arm 相关逻辑
      std::cerr << "Invalid or empty config, skipping ZSP angle setup."
                << std::endl;
    }
  }
  std::cout << "zsp_angle: " << sp.m_Input_ZSP_Angle << ","
            << sp1.m_Input_ZSP_Angle << std::endl;
  // std::cout << "zsp_para_left: "<< sp.m_Input_IK_ZSPPara[0] << "," <<
  // sp.m_Input_IK_ZSPPara[1] << "," << sp.m_Input_IK_ZSPPara[2] << std::endl;
  // std::cout << "zsp_para_right: "<< sp1.m_Input_IK_ZSPPara[0] << "," <<
  // sp1.m_Input_IK_ZSPPara[1] << "," << sp1.m_Input_IK_ZSPPara[2] << std::endl;
  // FX_InvKineSolvePara sp;
  for (i = 0; i < 4; i++) {
    for (j = 0; j < 4; j++) {
      sp.m_Input_IK_TargetTCP[i][j] = kine_mat_left[i][j];
      sp1.m_Input_IK_TargetTCP[i][j] = kine_mat_right[i][j];
    }
  }

  for (i = 0; i < 7; i++) {
    sp.m_Input_IK_RefJoint[i] = jv[i];
    sp1.m_Input_IK_RefJoint[i] = jv1[i];
  }

  if (FX_Robot_Kine_IK(0, &sp) == FX_FALSE) {
    printf("Robot_leftarm Inverse Kinamatics Error\n");
    return false;
  }
  if (FX_Robot_Kine_IK(1, &sp1) == FX_FALSE) {
    printf("Robot_rightarm Inverse Kinamatics Error\n");
    return false;
  }
  if (cfgOpt) {
    const ArmConfig &cfg = *cfgOpt;
    if (cfg.side == "left" && cfg.values[0] != 0) {
      sp.m_Input_ZSP_Angle = cfg.values[0];
      if (FX_Robot_Kine_IK_NSP(0, &sp) == FX_FALSE) {
        printf("IK Error\n");
      }
    } else if (cfg.side == "right" && cfg.values[0] != 0) {
      sp1.m_Input_ZSP_Angle = cfg.values[0];
      if (FX_Robot_Kine_IK_NSP(0, &sp1) == FX_FALSE) {
        printf("IK Error\n");
      }
    } else if (cfg.side == "dul" &&
               (cfg.values[0] != 0 || cfg.values[1] != 0)) {
      sp.m_Input_ZSP_Angle = cfg.values[0];
      sp1.m_Input_ZSP_Angle = cfg.values[1];
      if (FX_Robot_Kine_IK_NSP(0, &sp) == FX_FALSE ||
          FX_Robot_Kine_IK_NSP(1, &sp1) == FX_FALSE) {
        printf("IK Error\n");
      }
    }
  }

  for (int i = 0; i < 7; i++) {
    q.left.q.push_back(sp.m_Output_RetJoint[i]);
    q.right.q.push_back(sp1.m_Output_RetJoint[i]);
    // std::cout << "q.left.q[i] = " << q.left.q[i] << std::endl;
    // std::cout << "q.right.q[i] = " << q.right.q[i] << std::endl;
    // printf("q.left.q[%d] = %f\n", i, q.left.q[i]);
    // printf("q.right.q[%d] = %f\n", i, q.right.q[i]);
  }

  return true;
}

std::vector<DUL_JointPos> tianji_robot::MoveJDUL(const DUL_JointPos &targetPos,
                                                 double vel,
                                                 const OptParams &opt) {
  OnLogOff();
  OnLocalLogOff();
  bool log_switch = false;
  FX_LOG_SWITCH(log_switch);//关闭控制器日志
  DCSS dcss;
  const auto t_move_start = std::chrono::steady_clock::now();
  
  double jointsA[7] = {targetPos.left.q[0], targetPos.left.q[1],
                       targetPos.left.q[2], targetPos.left.q[3],
                       targetPos.left.q[4], targetPos.left.q[5],
                       targetPos.left.q[6]};
  double jointsB[7] = {targetPos.right.q[0], targetPos.right.q[1],
                       targetPos.right.q[2], targetPos.right.q[3],
                       targetPos.right.q[4], targetPos.right.q[5],
                       targetPos.right.q[6]};
  // 先确保已上使能（位置模式）
  if (!ensureEnabled()) {
    std::cerr << "[Robot] MoveJDUL aborted: arm not enabled" << std::endl;
    return {};
  }

  // 速度/加速度限制必须和关节目标放在同一帧，否则会被中间的状态帧冲掉，导致全速运动
  OnClearSet();
  OnSetJointLmt_A(vel, vel);
  OnSetJointLmt_B(vel, vel);
  OnSetJointCmdPos_A(jointsA);
  OnSetJointCmdPos_B(jointsB);   // 左右臂必须同一帧下发，否则右臂指令会被丢弃
  OnSetSend();
  usleep(200000);

  // 先等起步（LowSpdFlag=0），再等到位（=1）；起步超时 5s，总超时 120s
  bool started = false;
  for (int i = 0; i < 1200; ++i) {
    OnClearSet();
    OnSetJointLmt_A(vel, vel);   // 运动过程中持续保持限速
    OnSetJointLmt_B(vel, vel);
    OnClearErr_A();
    OnClearErr_B();
    OnSetSend();
    usleep(100000);
    OnGetBuf(&dcss);

    bool stopped = (dcss.m_Out[0].m_LowSpdFlag == FX_TRUE &&
                    dcss.m_Out[1].m_LowSpdFlag == FX_TRUE);
    if (!stopped) {
      started = true;
    } else if (started) {
      usleep(500000);   // 稳定后再返回
      std::cout << "move_done" << std::endl;
      {
        double sec = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - t_move_start).count();
        double maxd = 0;
        for (int j = 0; j < 7; ++j) {
          maxd = std::max(maxd, std::fabs(dcss.m_Out[0].m_FB_Joint_Pos[j] - jointsA[j]));
          maxd = std::max(maxd, std::fabs(dcss.m_Out[1].m_FB_Joint_Pos[j] - jointsB[j]));
        }
        if (FILE *fp = fopen("/tmp/arm_move.log", "a")) {
          fprintf(fp, "vel=%.1f%% dur=%.2fs maxdelta=%.2fdeg\n", vel, sec, maxd);
          fclose(fp);
        }
      }
      return std::vector<DUL_JointPos>{targetPos};
    } else if (i > 50) {
      // 没起步：如果当前已在目标位置，属于正常情况；否则是真没动
      OnGetBuf(&dcss);
      bool at_target = true;
      for (int j = 0; j < 7; ++j) {
        if (std::fabs(dcss.m_Out[0].m_FB_Joint_Pos[j] - jointsA[j]) > 0.5 ||
            std::fabs(dcss.m_Out[1].m_FB_Joint_Pos[j] - jointsB[j]) > 0.5) {
          at_target = false;
          break;
        }
      }
      if (at_target) {
        return std::vector<DUL_JointPos>{targetPos};
      }
      std::cerr << "[Robot] MoveJDUL: 机械臂没有起步（未使能/急停未复位）" << std::endl;
      return {};
    }
  }
  std::cerr << "[Robot] MoveJDUL: 超时未到位" << std::endl;
  return {};
}
std::vector<DUL_CartesianPos>
tianji_robot::MoveLDUL(const DUL_CartesianPos &targetPos, double vel,
                       const OptParams &opt) {
  OnLogOff();
  OnLocalLogOff();
  bool log_switch = false;
  FX_LOG_SWITCH(log_switch);
  DCSS dcss;
  FX_DOUBLE jv_left[7];
  FX_DOUBLE jv_right[7];
  OnGetBuf(&dcss);
  DUL_JointPos jp;
  for (int i = 0; i < 7; i++) {
    jp.left.q.push_back(dcss.m_Out[0].m_FB_Joint_Pos[i]);
    jp.right.q.push_back(dcss.m_Out[1].m_FB_Joint_Pos[i]);
    jv_left[i] = dcss.m_Out[0].m_FB_Joint_Pos[i];
    jv_right[i] = dcss.m_Out[1].m_FB_Joint_Pos[i];
    // std::cout << "jv_left[%d] = %f\n" << i << jv_left[i] << std::endl;
    // std::cout << "jv_right[%d] = %f\n" << i << jv_right[i] << std::endl;
  }

  if (auto refJointOpt = parseRefJointFromConfig(opt.config)) {
    // 仅当 left 有 exactly 7 个有效值时覆盖
    std::cout << "ans config optrefjoint" << std::endl;
    if (refJointOpt->left.q.size() == 7) {
      std::cout << "left q size is 7" << std::endl;
      for (int i = 0; i < 7; ++i) {
        jv_left[i] = static_cast<FX_DOUBLE>(refJointOpt->left.q[i]);
      }
      // 可选：调试日志
      std::cout << "Refjoint: 左臂使用配置值" << std::endl;
      std::cout << "jv_left: " << jv_left[0] << ", " << jv_left[1] << ", "
                << jv_left[2] << ", " << jv_left[3] << ", " << jv_left[4]
                << ", " << jv_left[5] << ", " << jv_left[6] << std::endl;
    }

    // 仅当 right 有 exactly 7 个有效值时覆盖
    if (refJointOpt->right.q.size() == 7) {
      std::cout << "right q size is 7" << std::endl;
      for (int i = 0; i < 7; ++i) {
        jv_right[i] = static_cast<FX_DOUBLE>(refJointOpt->right.q[i]);
      }
      // 可选：调试日志
      std::cout << "Refjoint: 右臂使用配置值" << std::endl;
      std::cout << "jv_right: " << jv_right[0] << ", " << jv_right[1] << ", "
                << jv_right[2] << ", " << jv_right[3] << ", " << jv_right[4]
                << ", " << jv_right[5] << ", " << jv_right[6] << std::endl;
    }

    // 可选：若两边均无效，可记录警告（避免静默失败）
    if (refJointOpt->left.q.size() != 7 && refJointOpt->right.q.size() != 7) {
      std::cerr << "Warning: Refjoint 配置关节数量错误(需7个),已回退至反馈值"
                << std::endl;
    }
  }

  DUL_ToolParam tool;
  DUL_CartesianPos pos;
  tool.left.tool = {0, 0, 0, 0, 0, 0};
  tool.right.tool = {0, 0, 0, 0, 0, 0};
  ForwardKineDUL(jp, tool, pos, opt);
  Vect6 start_left = {
      pos.left.x,  pos.left.y, pos.left.z, pos.left.rx,
      pos.left.ry, pos.left.rz}; //调用FX_Matrix42XYZABCDEG得到的XYZABC
  Vect6 start_right = {
      pos.right.x,  pos.right.y, pos.right.z, pos.right.rx,
      pos.right.ry, pos.right.rz}; //调用FX_Matrix42XYZABCDEG得到的XYZABC
  Vect6 end_left = {targetPos.left.x,  targetPos.left.y,  targetPos.left.z,
                    targetPos.left.rx, targetPos.left.ry, targetPos.left.rz};
  Vect6 end_right = {targetPos.right.x,  targetPos.right.y,
                     targetPos.right.z,  targetPos.right.rx,
                     targetPos.right.ry, targetPos.right.rz};

  CPointSet pset_movla_left;
  CPointSet pset_movla_right;
  if (FX_Robot_PLN_MOVLA(0, start_left, end_left, jv_left, vel, 10 * vel, 50,
                         &pset_movla_left) == FX_FALSE ||
      FX_Robot_PLN_MOVLA(1, start_right, end_right, jv_right, vel, 10 * vel, 50,
                         &pset_movla_right) == FX_FALSE) {
    std::cout << "Robot MOVLA Error" << std::endl;
    return std::vector<DUL_CartesianPos>{pos};
  } else {
    std::cout << "Robot MOVLA Success" << std::endl;
  }
  std::cout << "------------------------------" << std::endl;
  OnClearSet();
  // OnSetTargetState_A(1);
  // OnSetTargetState_B(1);
  // OnSetSend();
  // OnClearSet();
  OnSetJointLmt_A(100, 100);
  OnSetJointLmt_B(100, 100);
  OnSetSend();
  usleep(50000);

  int point_num1 = 0;
  int point_num0 = 0;
  point_num0 = pset_movla_left.OnGetPointNum();
  point_num1 = pset_movla_right.OnGetPointNum();
  std::cout << "[ONLINE] MOVL number of online pvt points left:" << point_num0
            << ", right:" << point_num1 << std::endl;
  double joints_left[7];
  double joints_right[7];

  for (long tag = 0; tag < (std::max(point_num0, point_num1));
       tag += 10) //规划点位为500HZ， 下采样为50HZ
  {
    if (tag < point_num0) {
      double *pvv1 = pset_movla_left.OnGetPoint(tag);
      if (pvv1 == NULL) {
        std::cout << "MOVLA left online pln Error, tag:" << tag << std::endl;
        return std::vector<DUL_CartesianPos>{pos};
        DUL_JointPos current_pos;
        OptParams opt;
        getActJointDUL(current_pos, opt);
        // std::cout << "current_pos.left.q[0] = " << current_pos.left.q[0] <<
        // std::endl; std::cout << "current_pos.left.q[1] = " <<
        // current_pos.left.q[1] << std::endl; std::cout <<
        // "current_pos.left.q[2] = " << current_pos.left.q[2] << std::endl;
        // std::cout << "current_pos.left.q[3] = " << current_pos.left.q[3] <<
        // std::endl; std::cout << "current_pos.left.q[4] = " <<
        // current_pos.left.q[4] << std::endl; std::cout <<
        // "current_pos.left.q[5] = " << current_pos.left.q[5] << std::endl;
        // std::cout << "current_pos.left.q[6] = " << current_pos.left.q[6] <<
        // std::endl;
        for (int i = 0; i < 7; i++)
          joints_left[i] = current_pos.left.q[i];

      } else {
        for (int i = 0; i < 7; i++)
          joints_left[i] = pvv1[i];
      }

      OnClearSet();
      OnSetJointCmdPos_A(joints_left);
      OnSetSend();
    }

    if (tag < point_num1) {
      double *pvv2 = pset_movla_right.OnGetPoint(tag);
      // std::cout << "tag2 " << tag << std::endl;
      if (pvv2 == NULL) {
        std::cout << "MOVLA right online pln Error, tag:" << tag << std::endl;
        // return std::vector<DUL_CartesianPos>{pos};
        DUL_JointPos current_pos;
        OptParams opt;
        getActJointDUL(current_pos, opt);
        // std::cout << "current_pos.right.q[0] = " << current_pos.right.q[0] <<
        // std::endl; std::cout << "current_pos.right.q[1] = " <<
        // current_pos.right.q[1] << std::endl; std::cout <<
        // "current_pos.right.q[2] = " << current_pos.right.q[2] << std::endl;
        // std::cout << "current_pos.right.q[3] = " << current_pos.right.q[3] <<
        // std::endl; std::cout << "current_pos.right.q[4] = " <<
        // current_pos.right.q[4] << std::endl; std::cout <<
        // "current_pos.right.q[5] = " << current_pos.right.q[5] << std::endl;
        // std::cout << "current_pos.right.q[6] = " << current_pos.right.q[6] <<
        // std::endl;
        for (int i = 0; i < 7; i++)
          joints_right[i] = current_pos.right.q[i];
      } else {
        for (int i = 0; i < 7; i++)
          joints_right[i] = pvv2[i];
      }
      OnClearSet();
      OnSetJointCmdPos_B(joints_right);
      OnSetSend();
    }
    usleep(10000);
  }
  std::cout << "------------------------------" << std::endl;
  return std::vector<DUL_CartesianPos>{targetPos};
}
bool tianji_robot::Servo_MoveJDUL(const std::vector<DUL_JointPos> &targetPos,
                                  double vel, const OptParams &opt) {
  OnClearSet();
  OnSetTargetState_A(1);
  OnSetTargetState_B(1);
  OnSetJointLmt_A(vel, vel);
  OnSetJointLmt_B(vel, vel);
  OnSetSend();
  // usleep(8000);
  for (size_t i = 0; i < targetPos.size(); ++i) {
    double jointsA[7] = {targetPos[i].left.q[0], targetPos[i].left.q[1],
                         targetPos[i].left.q[2], targetPos[i].left.q[3],
                         targetPos[i].left.q[4], targetPos[i].left.q[5],
                         targetPos[i].left.q[6]};
    double jointsB[7] = {targetPos[i].right.q[0], targetPos[i].right.q[1],
                         targetPos[i].right.q[2], targetPos[i].right.q[3],
                         targetPos[i].right.q[4], targetPos[i].right.q[5],
                         targetPos[i].right.q[6]};
    OnClearSet();
    bool result1 = OnSetJointCmdPos_A(jointsA);
    OnSetSend();
    bool result2 = OnSetJointCmdPos_B(jointsB);
    OnSetSend();
    usleep(20000); ////这里后续需要根据配置文件进行时间调整/////
    if (result1 == false || result2 == false) {
      printf("Robot Servo MoveJ Error\n");
      return false;
    }
  }
  printf("Robot Servo MoveJ Success\n");

  return true;
}

bool tianji_robot::Servo_MoveLDUL(
    const std::vector<DUL_CartesianPos> &targetPos, double vel,
    const OptParams &opt) {
  DCSS dcss;
  OnGetBuf(&dcss);
  DUL_JointPos q0;
  for (int i = 0; i < 7; i++) {
    q0.left.q.push_back(dcss.m_Out[0].m_FB_Joint_Pos[i]);
    q0.right.q.push_back(dcss.m_Out[1].m_FB_Joint_Pos[i]);
  }
  DUL_ToolParam tool;
  tool.left.tool = {0, 0, 0, 0, 0, 0}; ///暂时不带工具参数
  tool.right.tool = {0, 0, 0, 0, 0, 0};
  DUL_JointPos q;
  std::vector<DUL_JointPos> qs;

  for (size_t i = 0; i < targetPos.size(); ++i) {
    q.left.q.clear();
    q.right.q.clear();
    // std::cout << "targetPos: " << targetPos[i].left.x << " " <<
    // targetPos[i].left.y << " " << targetPos[i].left.z <<
    // ""<<targetPos[i].left.rx<< ""<<targetPos[i].left.ry << "" <<
    // targetPos[i].left.rz << std::endl; std::cout << "targetPos: " <<
    // targetPos[i].right.x << " " << targetPos[i].right.y << " " <<
    // targetPos[i].right.z << ""<<targetPos[i].right.rx<<
    // ""<<targetPos[i].right.ry << "" << targetPos[i].right.rz << std::endl;

    bool ik_result = InverseKineDUL(targetPos[i], q0, tool, q, opt);

    if (!ik_result) {
      printf("Robot Inverse Kinamatics Error\n");
      return false;
    }
    qs.push_back(q);
  }

  bool result = Servo_MoveJDUL(qs, vel, opt);
  // qs.clear();
  return true;
}

bool tianji_robot::getActJointDUL(DUL_JointPos &pos, const OptParams &opt) {
  DCSS dcss;
  OnClearSet();
  OnClearErr_A();
  OnClearErr_B();
  OnSetSend();
  bool result = OnGetBuf(&dcss);
  for (int i = 0; i < 7; i++) {
    pos.left.q.push_back(dcss.m_Out[0].m_FB_Joint_Pos[i]);
    pos.right.q.push_back(dcss.m_Out[1].m_FB_Joint_Pos[i]);
    // if (i == 1)
    // {
    //     pos.left.q[i] += 0.5;
    // }
    // printf("Robot getActJointDUL Success,left:%f,
    // right:%f\n",dcss.m_Out[0].m_FB_Joint_Pos[i],dcss.m_Out[1].m_FB_Joint_Pos[i]);
  }

  return true;
}

bool tianji_robot::getActPosDUL(DUL_CartesianPos &pos,
                                const DUL_ToolParam &tool,
                                const OptParams &opt) {
  OnClearSet();
  OnClearErr_A();
  OnClearErr_B();
  OnSetSend();
  DCSS dcss;
  OnGetBuf(&dcss);
  DUL_JointPos jp, jp1;
  DUL_CartesianPos pos1;

  for (int i = 0; i < 7; i++) {
    jp.left.q.push_back(dcss.m_Out[0].m_FB_Joint_Pos[i]);
    jp.right.q.push_back(dcss.m_Out[1].m_FB_Joint_Pos[i]);
    jp1.left.q.push_back(dcss.m_Out[0].m_FB_Joint_Pos[i]);
    jp1.right.q.push_back(dcss.m_Out[1].m_FB_Joint_Pos[i]);
    if (i == 1) {
      // std::cout << "jp.left.q[i]" << jp.left.q[i] << std::endl;
      jp.left.q[i] += 0.5;
      // std::cout << "jp.left.q[i]" << jp.left.q[i] << std::endl;
    }
  }
  // std::cout << "jp.left: " << jp.left.q[0]<<","<<jp.left.q[1]
  // <<","<<jp.left.q[2]<<","<<jp.left.q[3]
  // <<","<<jp.left.q[4]<<","<<jp.left.q[5]<<","<<jp.left.q[6] << std::endl;
  // std::cout << "jp.right: " << jp.right.q[0]<<","<<jp.right.q[1]
  // <<","<<jp.right.q[2]<<","<<jp.right.q[3]
  // <<","<<jp.right.q[4]<<","<<jp.right.q[5]<<","<<jp.right.q[6] << std::endl;
  // std::cout << "jp1.left: " << jp1.left.q[0]<<","<<jp1.left.q[1]
  // <<","<<jp1.left.q[2]<<","<<jp1.left.q[3]
  // <<","<<jp1.left.q[4]<<","<<jp1.left.q[5]<<","<<jp1.left.q[6] << std::endl;
  // std::cout << "jp1.right: " << jp1.right.q[0]<<","<<jp1.right.q[1]
  // <<","<<jp1.right.q[2]<<","<<jp1.right.q[3]
  // <<","<<jp1.right.q[4]<<","<<jp1.right.q[5]<<","<<jp1.right.q[6] <<
  // std::endl;

  OptParams opt1;
  // opt1.config = "2";
  // ForwardKineDUL(jp1, tool, pos1, opt1);
  opt1.config = "1";
  ForwardKineDUL(jp, tool, pos, opt1);

  return true;
}

bool tianji_robot::getActJointTorqueDUL(DUL_Torque &torque,
                                        const OptParams &opt) {
  DCSS dcss;
  OnClearSet();
  OnClearErr_A();
  OnClearErr_B();
  OnSetSend();
  OnGetBuf(&dcss);
  for (int i = 0; i < 7; i++) {
    torque.left.tau.push_back(dcss.m_Out[0].m_FB_Joint_SToq[i]);
    torque.right.tau.push_back(dcss.m_Out[1].m_FB_Joint_SToq[i]);
  }
  return true;
}

bool tianji_robot::getActCartForceDUL(DUL_CartesianTorque &force,
                                      const OptParams &opt) {
  OnClearSet();
  OnClearErr_A();
  OnClearErr_B();
  OnSetSend();
  DCSS dcss;
  bool result = OnGetBuf(&dcss);
  printf("Get Result:%d\n", result);
  FX_DOUBLE jv1[7] = {0};
  FX_DOUBLE jv2[7] = {0};
  FX_DOUBLE tau1[7] = {0};
  FX_DOUBLE tau2[7] = {0};
  for (int i = 0; i < 7; ++i) {

    jv1[i] = dcss.m_Out[0].m_FB_Joint_Pos[i];
    jv2[i] = dcss.m_Out[1].m_FB_Joint_Pos[i];
    tau1[i] = dcss.m_Out[0].m_EST_Joint_Force[i];
    tau2[i] = dcss.m_Out[1].m_EST_Joint_Force[i];
  }

  ///////计算雅可比矩阵///////
  FX_Jacobi jcb1, jcb2;

  if (FX_Robot_Kine_Jacb(0, jv1, &jcb1) == FX_FALSE ||
      FX_Robot_Kine_Jacb(0, jv2, &jcb2) == FX_FALSE) {
    printf("Compute Jacobian Error\n");
    return false;
  } else {
    printf("Compute Jacobian Success\n");
  }
  double wrench[2][6] = {0};
  if (!JointsTorque2Wrench(jcb1.m_Jcb, tau1, wrench[0]) ||
      !JointsTorque2Wrench(jcb2.m_Jcb, tau2, wrench[1])) {
    // printf("Compute Wrench Error\n");
    return false;
  } else {
    // printf("Compute Wrench Success\n");
    for (int i = 0; i < 6; ++i) {
      force.left.tau.push_back(wrench[0][i]);
      force.right.tau.push_back(wrench[1][i]);
    }
    return true;
  }
}

bool tianji_robot::set_motion_mode(int motion_type, double K[2][7],
                                   double D[2][7], int dgtype,
                                   DUL_ToolParam tool) {
  double kinePara[2][6];
  double dynPara[2][10];
  const double left_kine[] = {tool.left.tool.x,  tool.left.tool.y,
                              tool.left.tool.z,  tool.left.tool.rx,
                              tool.left.tool.ry, tool.left.tool.rz};
  std::copy(left_kine, left_kine + 6, kinePara[0]);

  const double right_kine[] = {tool.right.tool.x,  tool.right.tool.y,
                               tool.right.tool.z,  tool.right.tool.rx,
                               tool.right.tool.ry, tool.right.tool.rz};
  std::copy(right_kine, right_kine + 6, kinePara[1]);

  for (int i = 0; i < 10; ++i) {
    dynPara[0][i] = tool.left.dynPara[i];
    dynPara[1][i] = tool.right.dynPara[i];
  }
  OnClearSet();
  bool setpara_left_result = OnSetTool_A(kinePara[0], dynPara[0]);
  bool setpara_right_result = OnSetTool_B(kinePara[1], dynPara[1]);
  OnSetSend();
  usleep(50000);
  if (!setpara_left_result || !setpara_right_result) {
    std::cout << "set_tool_param_faild" << std::endl;
  } else {
    std::cout << "set_tool_param_succese" << std::endl;
  }
  DCSS t; //实例化订阅数据结构体， 连接后只需实例化一次
  switch (motion_type) {
  case 0: //位置模式
    OnClearSet();
    OnClearErr_A();
    OnClearErr_B();
    OnSetSend();
    usleep(50000);

    OnClearSet();
    OnSetJointLmt_A(100, 100);
    OnSetJointLmt_B(100, 100);
    OnSetSend();
    sleep(1);
    OnClearSet();
    OnSetTargetState_A(1); // 3:torque mode; 1:position mode
    OnSetTargetState_B(1);
    OnSetSend();
    sleep(1);
    OnGetBuf(&t); //订阅数据
    if (t.m_State[0].m_CurState != 1 || t.m_State[1].m_CurState != 1) {
      std::cout << "切换到位置模式失败" << std::endl;
      std::cout << "current state of  arm: " << t.m_State[0].m_CurState << ","
                << t.m_State[1].m_CurState << "\n"
                << std::endl;
      return false;
    } else {
      std::cout << "切换到位置模式成功" << std::endl;
      std::cout << "current state of  arm: " << t.m_State[0].m_CurState << ","
                << t.m_State[1].m_CurState << "\n"
                << std::endl;
      return true;
    }
    break;

  case 1: {//关节力模式
    OnClearSet();
    OnClearErr_A();
    OnClearErr_B();
    OnSetSend();
    usleep(50000);

    OnClearSet();
    OnSetJointKD_A(K[0], D[0]);
    OnSetJointKD_B(K[0], D[0]);
    OnSetSend();
    OnClearSet();
    OnSetJointLmt_A(100, 100);
    OnSetJointLmt_B(100, 100);
    OnSetSend();
    usleep(50000);
    //进关节拖动前先设置机器人运动控制模式为关节阻抗
    OnClearSet();
    OnSetTargetState_A(3); // 3:torque mode; 1:position mode
    OnSetTargetState_B(3);
    OnSetSend();
    usleep(50000);
    OnClearSet();
    OnSetImpType_A(1); // type = 1 关节阻抗;type = 2 坐标阻抗;type = 3 力控
    OnSetImpType_B(1);
    OnSetSend();
    usleep(50000);

    OnClearSet();
    OnSetDragSpace_A(dgtype);
    OnSetDragSpace_B(dgtype);
    OnSetSend();
    sleep(1);
    OnGetBuf(&t); //订阅数据
    auto start_time = std::chrono::steady_clock::now();
    const std::chrono::seconds timeout(5);
    while(true)
    {
        OnGetBuf(&t);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        auto current_time = std::chrono::steady_clock::now();
        if (current_time - start_time > timeout) return false;
        if (t.m_State[0].m_CurState == 3 && t.m_State[1].m_CurState == 3 &&
            t.m_In[0].m_ImpType == 1 && t.m_In[1].m_ImpType == 1) return true;
    }
    break;
  }

  case 2: {///笛卡尔力控
    OnClearSet();
    OnClearErr_A();
    OnClearErr_B();
    OnSetSend();
    usleep(50000);

    OnClearSet();
	OnSetJointLmt_A(100, 100);
    OnSetJointLmt_B(100, 100);
    OnSetSend();
    usleep(50000);
	
    OnClearSet();
	OnSetCartKD_A(K[1], D[1], 3);
    OnSetCartKD_B(K[1], D[1], 3);
    
    OnSetSend();
    usleep(50000);
	
    OnClearSet();
    OnSetTargetState_A(3); // 3:torque mode; 1:position mode
    OnSetTargetState_B(3);
    OnSetSend();
    usleep(50000);

    OnClearSet();
    OnSetImpType_A(2); // type = 1 关节阻抗;type = 2 坐标阻抗;type = 3 力控
    OnSetImpType_B(2);
    OnSetSend();
    usleep(20000);
    OnGetBuf(&t); //订阅数据
	auto start_time = std::chrono::steady_clock::now();
	const std::chrono::seconds timeout(5);
	while(true){
		OnGetBuf(&t);
		std::this_thread::sleep_for(std::chrono::milliseconds(20));
		auto current_time = std::chrono::steady_clock::now();
        if (current_time - start_time >= timeout) {
            std::cout << "切换到力矩模式超时！" << std::endl;
            return false;
        }
		if (t.m_State[0].m_CurState != 3 || t.m_State[1].m_CurState != 3 ||
        t.m_In[0].m_ImpType != 2 || t.m_In[1].m_ImpType != 2) {
            std::cout << "切换到力矩模式失败" << std::endl;
            std::cout << "current state of  arm: " << t.m_State[0].m_CurState << ","
                << t.m_State[1].m_CurState << "\n"<< std::endl;
            std::cout << "current ImpType of  arm: " << t.m_In[0].m_ImpType << ","
                << t.m_In[1].m_ImpType << "\n"<< std::endl;
            std::cout << "send K:" << K[1][0] << ", " << K[1][1] << ", " << K[1][2];
            std::cout << "tianji receive K: 左臂[" << t.m_In[0].m_Cart_K[0] << ", " << t.m_In[0].m_Cart_K[1] << ", " << t.m_In[0].m_Cart_K[2] << "], 右臂["
                << t.m_In[1].m_Cart_K[0] << ", " << t.m_In[1].m_Cart_K[1] << ", " << t.m_In[1].m_Cart_K[2] << "]" << std::endl;
		} else {
			std::cout << "切换到力矩模式成功" << std::endl;
			std::cout << "current state of  arm: " << t.m_State[0].m_CurState << ","
                << t.m_State[1].m_CurState << "\n"
                << std::endl;
            std::cout << "current ImpType of  arm: " << t.m_In[0].m_ImpType << ","
                << t.m_In[1].m_ImpType << "\n"
                << std::endl;
			std::cout << "send K:" << K[1][0] << ", " << K[1][1] << ", " << K[1][2];
			std::cout << "tianji receive K: 左臂[" << t.m_In[0].m_Cart_K[0] << ", " << t.m_In[0].m_Cart_K[1] << ", " << t.m_In[0].m_Cart_K[2] << "], 右臂[" 
				<< t.m_In[1].m_Cart_K[0] << ", " << t.m_In[1].m_Cart_K[1] << ", " << t.m_In[1].m_Cart_K[2] << "]" << std::endl;
			auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(current_time - start_time);
			long long elapsed_ms_value = elapsed_ms.count();
			std::cout << "time: " << elapsed_ms_value << "ms" << std::endl;
			return true;
		}
	}
  break;}

  case 3:
    usleep(50000);
    OnClearSet();
    OnSetTargetState_A(0); // 3:torque mode; 1:position mode
    OnSetTargetState_B(0);
    OnSetSend();
    sleep(1);
    OnGetBuf(&t); //订阅数据
    std::cout << "current state of  arm: " << t.m_State[0].m_CurState << ","
              << t.m_State[1].m_CurState << "\n"
              << std::endl;
    if (t.m_State[0].m_CurState != 0 || t.m_State[1].m_CurState != 0) {
      std::cout << "切换到位置模式前下使能失败" << std::endl;
      std::cout << "current state of  arm: " << t.m_State[0].m_CurState << ","
                << t.m_State[1].m_CurState << "\n"
                << std::endl;
      return false;
    } else {
      std::cout << "切换到位置模式前下使能成功" << std::endl;
      std::cout << "current state of  arm: " << t.m_State[0].m_CurState << ","
                << t.m_State[1].m_CurState << "\n"
                << std::endl;
      return true;
    }
    break;

  default:
    OnClearSet();
    OnClearErr_A();
    OnClearErr_B();
    OnSetSend();
    usleep(50000);

    OnClearSet();
    OnSetJointLmt_A(100, 100);
    OnSetJointLmt_B(100, 100);
    OnSetSend();
    usleep(50000);
    //进关节拖动前先设置机器人运动控制模式为关节阻抗
    OnClearSet();
    OnSetTargetState_A(1); // 3:torque mode; 1:position mode
    OnSetTargetState_B(1);
    OnSetSend();
    usleep(50000);
    OnGetBuf(&t); //订阅数据
    if (t.m_State[0].m_CurState != 1 || t.m_State[1].m_CurState != 1) {
      std::cout << "切换到位置模式失败" << std::endl;
      std::cout << "current state of  arm: " << t.m_State[0].m_CurState << ","
                << t.m_State[1].m_CurState << "\n"
                << std::endl;
      return false;
    } else {
      std::cout << "切换到位置模式成功" << std::endl;
      std::cout << "current state of  arm: " << t.m_State[0].m_CurState << ","
                << t.m_State[1].m_CurState << "\n"
                << std::endl;
      return true;
    }
    break;
  }
}

bool tianji_robot::checkInpos() {
  DCSS dcss;
  OnClearSet();
  OnClearErr_A();
  OnClearErr_B();
  OnSetSend();
  OnGetBuf(&dcss);

  if (dcss.m_Out[0].m_LowSpdFlag == FX_TRUE &&
      dcss.m_Out[1].m_LowSpdFlag == FX_TRUE) {
    return true;
  } else {
    return false;
  }
}

std::array<bool, 2> compare_poses(const DUL_CartesianPos &p1,
                                  const DUL_CartesianPos &p2) {
  constexpr double POS_EPS = 1e-4;
  constexpr double ORI_EPS = 1e-3;
  auto is_close = [](double a, double b, double eps) {
    return std::abs(a - b) <= eps;
  };

  bool left_equal = is_close(p1.left.x, p2.left.x, POS_EPS) &&
                    is_close(p1.left.y, p2.left.y, POS_EPS) &&
                    is_close(p1.left.z, p2.left.z, POS_EPS) &&
                    is_close(p1.left.rx, p2.left.rx, ORI_EPS) &&
                    is_close(p1.left.ry, p2.left.ry, ORI_EPS) &&
                    is_close(p1.left.rz, p2.left.rz, ORI_EPS);

  bool right_equal = is_close(p1.right.x, p2.right.x, POS_EPS) &&
                     is_close(p1.right.y, p2.right.y, POS_EPS) &&
                     is_close(p1.right.z, p2.right.z, POS_EPS) &&
                     is_close(p1.right.rx, p2.right.rx, ORI_EPS) &&
                     is_close(p1.right.ry, p2.right.ry, ORI_EPS) &&
                     is_close(p1.right.rz, p2.right.rz, ORI_EPS);

  return {left_equal, right_equal};
}
std::unique_ptr<RobotInterface> tianji_robotFactory::CreateRobot() {

  return std::make_unique<tianji_robot>();
}
