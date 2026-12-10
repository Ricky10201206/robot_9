#ifndef JOINT_DRIVER_COMMUNICATION_ETHERCAT_ADAPTER_H
#define JOINT_DRIVER_COMMUNICATION_ETHERCAT_ADAPTER_H

#include <memory>
#include <thread>
#include <atomic>
#include <array>

#include "communication/bus_interface.h"
#include "common/config.h"
#include "utils/simple_queue.h"

// 厂家代码头文件
#include "ecat/task.hpp" // ecat::task
#include "ecat/niic_api.hpp"
#include "ecat/s2s_func.hpp"
#include "communication/ethercat/power.hpp" // power 类
#include "communication/ethercat/bit_pattern.hpp"
#include "communication/ethercat/axis.hpp"

namespace joint_driver
{

class RobotManager;

class EtherCATAdapter : public BusInterface
{
public:
    explicit EtherCATAdapter(const JointConfig& j_cfg);
    ~EtherCATAdapter() override;

    // BusInterface 实现
    uint32_t init() override;
    uint32_t start() override;
    uint32_t close() override;
    uint32_t zeroAxes(const std::array<bool, MAX_AXES>& mask) override;
    uint32_t readJoints(JointVector& joints, uint64_t* ts) override;
    uint32_t getPower(std::vector<bool>& enabled) override;
    uint32_t isMoving(std::vector<bool>& moving) override;
    uint32_t pushCommand(const MotorCommand& cmd) override;
    int getAxisCount() const override { return axis_count_; }
    bool isOperational() const override { return running_.load(); }
    uint32_t getLastError() const override { return last_error_; }
    void setRobotManager(RobotManager* mgr) override { mgr_ = mgr; }

private:
    struct DecelState
    {
        bool active       = false;
        bool direction    = true; // true = 正方向, false = 负方向
        double decel_rate = 0.0;  // 减速度绝对值 cnt/s^2
        double speed_cmd  = 0.0;  // 当前命令速度 cnt/s（带方向）
        int32_t last_pos  = 0;    // 差分估算用
    };

    uint32_t readSnap(JointSnapshot& snap);
    void processCommand(const MotorCommand& cmd);
    void initScales();
    // bool writeSDO(ecat::sdo_request* sdo, int32_t param);
    // bool readSDO(ecat::sdo_request* sdo, int32_t& param);
    int32_t radToEnc(uint axis, double rad) const;
    double encToRad(uint axis, int32_t enc) const;
    double encToRadVel(uint axis, double enc) const;
    // Deceleration
    void startDeceleration(size_t i, MotorCommand::Type type);
    bool applyDeceleration(size_t i);
    int getWriteIdx() const { return 1 - readable_idx_.load(std::memory_order_acquire); }
    void swapBuffers()
    { readable_idx_.store(1 - readable_idx_.load(std::memory_order_relaxed), std::memory_order_release); }
    template <typename T> bool writeSDO(ecat::sdo_request* sdo, T param)
    {
        sdo->data<T>(param);
        sdo->write();
        auto state = sdo->state();

        auto start = std::chrono::steady_clock::now();
        while (running_.load())
        {
            auto elapsed =
                std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count();
            if (elapsed > 100)
            {
                JOINT_LOG_ERROR("[EC] [zeroAxes] Write {} timeout (100ms)!", static_cast<long long>(param));
                return false;
            }
            if (state == ecat::request_state::success) return true;
            else if (state == ecat::request_state::error)
            {
                JOINT_LOG_ERROR("[EC] [zeroAxes] Write {} error!", static_cast<long long>(param));
                sdo->write();
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            state = sdo->state();
        }
        return state == ecat::request_state::success;
    }
    template <typename T> bool readSDO(ecat::sdo_request* sdo, T& param)
    {
        sdo->read();
        auto start = std::chrono::steady_clock::now();
        while (running_.load())
        {
            auto elapsed =
                std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count();
            if (elapsed > 100)
            {
                JOINT_LOG_ERROR("[EC] readSDO {} timeout (100ms)!", static_cast<long long>(param));
                return false;
            }
            if (sdo->state() == ecat::request_state::success)
            {
                param = sdo->data<T>();
                return true;
            }
            else if (sdo->state() == ecat::request_state::error)
            {
                JOINT_LOG_ERROR("[EC] readSDO error!");
                sdo->read();
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        return false;
    }

    // Configuration
    double dt_;
    EtherCATConfig cfg_;
    uint cfg_axis_count_, cfg_axis_max_ind_;
    JointVector joints_offset_;
    std::vector<MotorType> motors_type_;
    std::vector<int> encoder_resolutions_, reduction_ratios_, joints_direction_;
    // deceleration
    std::vector<DecelState> decel_;

    // EC task
    std::unique_ptr<ecat::task> task_;
    // Axes control
    uint axis_count_;
    std::vector<std::unique_ptr<axis_data>> axes_;
    std::vector<std::unique_ptr<Power>> power_ctrls_;
    std::vector<ecat::sdo_request*> sdo_zombies_;

    // Motor state command queue
    SimpleQueue<MotorCommand, 4096> cmd_queue_;
    // Snapshot buffer
    JointSnapshot buffers_[2];
    std::atomic<int> readable_idx_{0};

    // State
    std::atomic<bool> running_{false};
    std::atomic<uint32_t> last_error_{0};

    // RT 线程
    std::thread wait_thread_; // 专门用于等待 task_->wait() 的线程

    // 转换系数
    std::vector<double> enc_to_rad_;
    std::vector<double> rad_to_enc_;

    // 适配器管理器
    RobotManager* mgr_ = nullptr;

    // 速度阈值（rad/s），低于此值认为静止
    static constexpr double VELOCITY_THRESHOLD = 0.0105;
};

} // namespace joint_driver

#endif // JOINT_DRIVER_COMMUNICATION_ETHERCAT_ADAPTER_H