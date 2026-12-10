#ifndef JOINT_DRIVER_COMMUNICATION_CAN_ADAPTER_H
#define JOINT_DRIVER_COMMUNICATION_CAN_ADAPTER_H

#include <memory>
#include <thread>
#include <atomic>
#include <array>

#include "communication/bus_interface.h"
#include "common/config.h"
#include "utils/simple_queue.h"

namespace joint_driver
{

class RobotManager;

class CanAdapter : public BusInterface
{
public:
    explicit CanAdapter(const CANConfig& config) {};
    ~CanAdapter() override {};

    // BusInterface 实现
    uint32_t init() override { return SUCCESS; };
    uint32_t start() override { return SUCCESS; };
    uint32_t close() override { return SUCCESS; };
    uint32_t zeroAxes(const std::array<bool, MAX_AXES>& mask) override { return SUCCESS; };
    uint32_t readJoints(JointVector& joints, uint64_t* ts) override { return SUCCESS; };
    uint32_t getPower(std::vector<bool>& enabled) override { return SUCCESS; };
    uint32_t isMoving(std::vector<bool>& moving) override { return false; };
    uint32_t pushCommand(const MotorCommand& cmd) override { return SUCCESS; };
    int getAxisCount() const override { return axis_count_; }
    bool isOperational() const override { return running_; }
    uint32_t getLastError() const override { return last_error_; }
    void setRobotManager(RobotManager* mgr) override { mgr_ = mgr; }

private:
    // Helper functions
    int getWriteIdx() const { return 1 - readable_idx_.load(std::memory_order_acquire); }
    void swapBuffers()
    { readable_idx_.store(1 - readable_idx_.load(std::memory_order_relaxed), std::memory_order_release); }

    // 配置
    CANConfig config_;

    // 轴数据
    int axis_count_;

    // 队列 (主线程 → RT线程)
    SimpleQueue<MotorCommand, 4096> cmd_queue_;
    // 双缓冲区
    JointSnapshot buffers_[2];
    std::atomic<int> readable_idx_{0};

    // 状态
    std::atomic<bool> running_{false};
    // std::atomic<bool> stop_requested_{false};
    std::atomic<uint32_t> last_error_{0};

    // RT 线程
    std::thread wait_thread_; // 专门用于等待 task_->wait() 的线程

    // 转换系数
    std::vector<double> enc_to_rad_;
    std::vector<double> rad_to_enc_;

    // 适配器管理器
    RobotManager* mgr_ = nullptr;

    // 速度阈值（编码器/周期），低于此值认为静止
    static constexpr int32_t VELOCITY_THRESHOLD = 10;
};

} // namespace joint_driver

#endif // JOINT_DRIVER_COMMUNICATION_ETHERCAT_ADAPTER_H