#include <Eigen/Geometry>
#include <chrono>
#include <ctime>
#include <iomanip>
#include <sstream>

#include "auxiliary_tools.h"
#include "math_utils.h"
#include "../../redis/RedisClient.h"
#include "../points_calculation/chc_common.h"

// 解析JSON 字符串 → PerceptionData
bool PerceptionJsonParser::parse(const nlohmann::json &jsonStr, PerceptionData &outData)
{
  try
  {
    outData.boxInfos.clear();
    for (auto &category : jsonStr.items())
    {
      const std::string &categoryKey = category.key();
      if (categoryKey == "1")
      {
        const nlohmann::json &categoryObj = category.value();
        for (auto &it : categoryObj.items())
        {
          const nlohmann::json &obj = it.value();
          BoxInfo boxInfo;
          if (!parseBoxInfo(obj, boxInfo)) continue;
          if (categoryKey == "1") outData.boxInfos.push_back(boxInfo);
        }
      }
    }
    return true;
  }
  catch (const nlohmann::json::parse_error &e)
  {
    LOG_ERROR("JSON parsing error: {}", e.what());
    return false;
  }
}

// 辅助函数: 解析单个 box/pallet 对象
bool PerceptionJsonParser::parseBoxInfo(const nlohmann::json &obj, BoxInfo &boxInfo)
{
  LOG_DEBUG("Parsing box object: {}", obj.dump());
  // global_idx
  if (!obj.contains("global_idx") || !obj["global_idx"].is_number())
  {
    LOG_WARN("Missing or invalid 'global_idx' field");
    return false;
  }
  boxInfo.box_id = obj["global_idx"].get<int>();

  // RT_box_to_camera
  if (!obj.contains("RT_box_to_camera"))
  {
    LOG_WARN("Missing or invalid 'RT_box_to_camera'");
    return false;
  }
  const auto &RTBoxCamera = obj["RT_box_to_camera"];

  if (!RTBoxCamera.is_string() && !RTBoxCamera.is_null())
  {
    boxInfo.RT_box_to_camera = RTBoxCamera.get<std::vector<std::vector<double>>>();
  }

  // boxsize
  if (!obj.contains("size"))
  {
    LOG_WARN("Missing or invalid 'size'");
    return false;
  }
  const auto &BoxSize = obj["size"];

  if (!BoxSize.is_string() && !BoxSize.is_null())
  {
    boxInfo.boxsize = BoxSize.get<std::vector<double>>();
  }
  return true;
}

// 根据ID找箱子
std::optional<BoxInfo> PerceptionJsonParser::findBoxByGlobalIdx(const PerceptionData &data,
                                                                int global_idx)
{
  for (const auto &box : data.boxInfos)
  {
    if (box.box_id == global_idx)
    {
      return box; // 找到，返回副本（或可改为返回指针）
    }
  }
  LOG_INFO(" No find global_idx");
  return std::nullopt; // 未找到
}

std::vector<std::vector<double>> PerceptionJsonParser::getTargetPoseByBoxId(int boxId)
{
  try
  {
    std::string data = RedisClient::getInstance_vision().lrange("thread_safe_queue", 0, 0);
    if (data.empty())
    {
      LOG_ERROR("Redis队列为空");
      return {};
    }

    auto j_data = nlohmann::json::parse(data);
    if (!j_data.contains(std::to_string(boxId)))
    {
      LOG_ERROR("JSON中不存在boxId: {}", boxId);
      return {};
    }

    auto &box_data = j_data[std::to_string(boxId)];
    if (!box_data.contains("RT_box_to_camera"))
    {
      LOG_ERROR("boxId {} 缺少 RT_box_to_camera 字段", boxId);
      return {};
    }

    auto rt = box_data["RT_box_to_camera"].get<std::vector<std::vector<double>>>();
    std::pair<std::array<double, 6>, std::array<double, 6>> pose1 = calc_eyes2ArmBase_pose(rt);
    std::vector<std::vector<double>> pose2 = {std::vector<double>(pose1.first.begin(), pose1.first.end()), 
                                              std::vector<double>(pose1.second.begin(), pose1.second.end())};
    return pose2;
  }
  catch (const nlohmann::json::exception &e)
  {
    LOG_ERROR("JSON处理异常: {}", e.what());
  }
  catch (const std::exception &e)
  {
    LOG_ERROR("系统异常: {}", e.what());
  }
  return {};
};

// 获取毫秒级时间
std::string get_current_time_with_ms()
{
  using namespace std::chrono;

  auto now = system_clock::now();

  //拆分：秒级部分 + 毫秒部分
  auto now_ms = duration_cast<milliseconds>(now.time_since_epoch()) % 1000;
  std::time_t now_time_t = system_clock::to_time_t(now);

  // 3. 格式化（线程安全！使用 localtime_r 避免多线程问题）
  std::tm tm_buf;
  localtime_r(&now_time_t, &tm_buf);

  std::ostringstream oss;
  oss << std::put_time(&tm_buf, "%Y-%m-%d %H:%M:%S") << '.' << std::setfill('0')
      << std::setw(3) << now_ms.count();
  return oss.str();
}

// 加载夹抱位姿示教参数
void loadClampPoseParams(Eigen::Matrix4d& teach_l, Eigen::Matrix4d& teach_r, 
                         Eigen::Matrix4d& vision_l, Eigen::Matrix4d& vision_r)
{
  teach_l = PosVector2Tr(GlobalConfig::config.left_hug_pose_teach);
  teach_r = PosVector2Tr(GlobalConfig::config.right_hug_pose_teach);
  vision_l = PosVector2Tr(GlobalConfig::config.left_hug_pose_vision);
  vision_r = PosVector2Tr(GlobalConfig::config.right_hug_pose_vision);
}

// 加载铲抱位姿示教参数
void loadGraspPoseParams(Eigen::Matrix4d& teach_l, Eigen::Matrix4d& teach_r, 
                         Eigen::Matrix4d& vision_l, Eigen::Matrix4d& vision_r)
{
  teach_l = PosVector2Tr(GlobalConfig::config.left_grasp_pose_teach);
  teach_r = PosVector2Tr(GlobalConfig::config.right_grasp_pose_teach);
  vision_l = PosVector2Tr(GlobalConfig::config.left_grasp_pose_vision);
  vision_r = PosVector2Tr(GlobalConfig::config.right_grasp_pose_vision);
}

// 加载拨箱示教参数
void loadPushPoseParams(Eigen::Matrix4d& teach_l, Eigen::Matrix4d& teach_r, 
                        Eigen::Matrix4d& vision_l, Eigen::Matrix4d& vision_r)
{
  teach_l = PosVector2Tr(GlobalConfig::config.left_pushPose_teach);
  teach_r = PosVector2Tr(GlobalConfig::config.right_pushPose_teach);
  vision_l = PosVector2Tr(GlobalConfig::config.left_pushPose_vision);
  vision_r = PosVector2Tr(GlobalConfig::config.right_pushPose_vision);
}

// 打印向量
void print_vector(const std::vector<double> &vec)
{
  std::cout << "[ ";
  for (const auto &val : vec)
  {
    std::cout << val << " ";
  }
  std::cout << "]\n";
}

// 仅用于调试串口帧；失败路径不走 logger 以外的输出 (夹爪命令信息)
void log_hex_frame(const char *tag, const unsigned char *data_ptr, long size_int) 
{
  std::ostringstream oss;
  oss << tag;
  for (long i = 0; i < size_int; i++) 
  {
    oss << std::hex << std::uppercase << std::setfill('0') << std::setw(2)
        << static_cast<int>(data_ptr[i]) << ' ';
  }
  oss << std::dec << "\n数据长度: " << size_int;
  LOG_DEBUG("{}", oss.str());
}
