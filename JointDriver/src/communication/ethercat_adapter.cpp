#include "communication/ethercat_adapter.h"
#include "robot_manager.h"

#include <cmath>
#include <chrono>
#include <unistd.h>
#include <signal.h>
#include <sys/mman.h>

#include "utils/logger.h"

namespace joint_driver
{

EtherCATAdapter::EtherCATAdapter(const JointConfig& j_cfg) : cfg_(j_cfg.comm.ethercat), axis_count_(0)
{
    cfg_axis_count_   = j_cfg.axis_count;
    cfg_axis_max_ind_ = j_cfg.axis_max_ind;
    dt_               = cfg_.cycle_time_ns / 1e9;

    motors_type_.resize(cfg_axis_count_);
    encoder_resolutions_.resize(cfg_axis_count_);
    reduction_ratios_.resize(cfg_axis_count_);
    joints_direction_.resize(cfg_axis_count_);
    joints_offset_.resize(cfg_axis_count_);
    decel_.resize(cfg_axis_count_);
    for (const auto& robot : j_cfg.robots)
        for (uint i = 0; i < robot.dof; ++i)
        {
            motors_type_[robot.joints_motor[i]]         = robot.motors_type[i];
            encoder_resolutions_[robot.joints_motor[i]] = robot.encoder_resolutions[i];
            reduction_ratios_[robot.joints_motor[i]]    = robot.reduction_ratios[i];
            joints_direction_[robot.joints_motor[i]]    = robot.joints_direction[i];
            joints_offset_(robot.joints_motor[i])       = robot.joints_offset[i];

            // 0.5 m/s^2
            decel_[robot.joints_motor[i]].decel_rate = 1.0;
            // decel_[robot.joints_motor[i]].decel_rate = robot.max_accs[i] / 3.0;
        }
}

EtherCATAdapter::~EtherCATAdapter() { close(); }

uint32_t EtherCATAdapter::init()
{
    initScales();
    JOINT_LOG_INFO("[EC] Creating task for master {} ...", cfg_.master_index);
    try
    {
        task_ = std::make_unique<ecat::task>(cfg_.master_index);
    }
    catch (const std::exception& e)
    {
        JOINT_LOG_ERROR("[EC] Failed to create task: {} !", e.what());
        last_error_ = ERR_BUS_OPEN_FAIL;
        return ERR_BUS_OPEN_FAIL;
    }

    JOINT_LOG_INFO("[EC] Initializing task ...");
    try
    {
        // 设置实时参数
        task_->priority(cfg_.rt_priority);

        cpu_set_t cpus;
        CPU_ZERO(&cpus);
        CPU_SET(cfg_.rt_affinity, &cpus);
        task_->cpu_affinity(&cpus, sizeof(cpus));
        task_->record(false);

        // task_->set_interval(cfg_.cycle_time_ns);

        // 加载 ENI 文件或配置
        if (!cfg_.eni_file.empty())
        {
            JOINT_LOG_INFO("[EC] Loading ENI file: {}", cfg_.eni_file);
            task_->load_eni(cfg_.eni_file, cfg_.cycle_time_ns);
        }
        else
        {
            JOINT_LOG_INFO(
                "[EC] Set cycle time: {} ms, shift time: {} ms", cfg_.cycle_time_ns / 1000000,
                cfg_.shift_time_ns / 1000000
            );
            task_->cycle_time(cfg_.cycle_time_ns, cfg_.shift_time_ns);
            task_->dc_mode(ecat::dc_mode::master_follow_slave);
        }

        // 配置回调：注册 PDO 和轴
        JOINT_LOG_INFO("[EC] Setting configuration callback...");
        task_->set_config_callback(
            [this]()
            {
                uint16_t slave_count = task_->slave_count();
                axis_count_          = 0;

                // for (uint16_t s = 0; s < slave_count && s < 1; ++s)
                for (uint16_t s = 0; s < slave_count; ++s)
                {
                    if (task_->profile_no(s) != 402) continue; // 非 CiA402 跳过

                    int slots = task_->slots_count(s);
                    int inc   = task_->slot_index_increment(s);
                    if (slots <= 0) slots = 1;

                    for (int i = 0; i < slots; ++i)
                    {
                        int offset      = i * inc;
                        auto axis       = std::make_unique<axis_data>();
                        axis->slave_pos = s;
                        axis->axis_id   = axis_count_++;

                        // 注册 PDO 条目
                        bool reg_success = true;
                        reg_success      = task_->try_register_pdo_entry(
                            axis->control_word, s, {static_cast<ecat::pdo_index_type>(0x6040 + offset), 0}
                        );
                        if (!reg_success)
                        {
                            reg_success = true;
                            JOINT_LOG_WARN("[EC] Failed to register 'control_word' for slave {}", s);
                        }
                        reg_success = task_->try_register_pdo_entry(
                            axis->status_word, s, {static_cast<ecat::pdo_index_type>(0x6041 + offset), 0}
                        );
                        if (!reg_success)
                        {
                            reg_success = true;
                            JOINT_LOG_WARN("[EC] Failed to register 'status_word' for slave {}", s);
                        }
                        reg_success = task_->try_register_pdo_entry(
                            axis->target_position, s, {static_cast<ecat::pdo_index_type>(0x607a + offset), 0}
                        );
                        if (!reg_success)
                        {
                            reg_success = true;
                            JOINT_LOG_WARN("[EC] Failed to register 'target_position' for slave {}", s);
                        }
                        reg_success = task_->try_register_pdo_entry(
                            axis->position_actual_value, s, {static_cast<ecat::pdo_index_type>(0x6064 + offset), 0}
                        );
                        if (!reg_success)
                        {
                            reg_success = true;
                            JOINT_LOG_WARN("[EC] Failed to register 'position_actual_value' for slave {}", s);
                        }
#if HAS_VELOCITY_FEEDBACK
                        reg_success = task_->try_register_pdo_entry(
                            axis->velocity_actual_value, s, {static_cast<ecat::pdo_index_type>(0x606C + offset), 0}
                        );
                        if (!reg_success)
                        {
                            reg_success = true;
                            JOINT_LOG_WARN("[EC] Failed to register 'velocity_actual_value' for slave {}", s);
                        }
#endif
                        reg_success = task_->try_register_pdo_entry(
                            axis->mode_of_operation, s, {static_cast<ecat::pdo_index_type>(0x6060 + offset), 0}
                        );
                        if (!reg_success)
                        {
                            reg_success = true;
                            JOINT_LOG_WARN("[EC] Failed to register PDO 'mode_of_operation' for slave {}", s);
                        }
                        reg_success = task_->try_register_pdo_entry(
                            axis->mode_of_operation_display, s, {static_cast<ecat::pdo_index_type>(0x6061 + offset), 0}
                        );
                        if (!reg_success)
                        {
                            reg_success = true;
                            JOINT_LOG_WARN("[EC] Failed to register PDO 'mode_of_operation_display' for slave {}", s);
                        }

                        axis->home_mode = false;
                        axis->mode      = 8;
                        axes_.push_back(std::move(axis));
                        power_ctrls_.push_back(std::make_unique<Power>());
                        power_ctrls_.back()->axis = axes_.back().get();
                    }
                }

                JOINT_LOG_INFO("[EC] Registered {} axes.", axis_count_);
                if (axis_count_ < cfg_axis_count_ || axis_count_ < cfg_axis_max_ind_ + 1)
                {
                    running_.store(false);
                    JOINT_LOG_ERROR(
                        "[EC] Axis count ({}) does not match configuration: count {}, max_ind {}!", axis_count_,
                        cfg_axis_count_, cfg_axis_max_ind_
                    );
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                    close();
                }
            }
        );

        // 接收回调：处理队列命令
        JOINT_LOG_INFO("[EC] Setting receive callback...");
        task_->set_receive_callback(
            [this]()
            {
                if (!running_.load()) running_.store(true);
                static std::array<int32_t, MAX_AXES> last_encs{};
                // static std::array<int32_t, MAX_AXES> counts{0};

                // 1. 获取写入缓冲区
                int write_idx = getWriteIdx();
                auto& snap    = buffers_[write_idx];

                // 2. 更新时间戳 (纳秒 ns)
                snap.ts = std::chrono::duration_cast<std::chrono::nanoseconds>(
                              std::chrono::system_clock::now().time_since_epoch()
                )
                              .count();

                // 3. 更新所有轴位置和使能状态
                for (uint i = 0; i < axis_count_ && i < MAX_AXES; ++i)
                    if (axes_[i])
                    {
                        snap.raws[i]    = *axes_[i]->position_actual_value;
                        snap.joints[i]  = encToRad(i, snap.raws[i]);
                        snap.enabled[i] = power_ctrls_[i]->status;

                        snap.velocity[i] = encToRadVel(i, static_cast<double>(snap.raws[i] - last_encs[i]) / dt_);
                        snap.moving[i]   = (std::abs(snap.velocity[i]) > VELOCITY_THRESHOLD);
                        last_encs[i]     = snap.raws[i];
#if HAS_VELOCITY_FEEDBACK
                        int32_t raw      = *axes_[i]->velocity_actual_value;
                        snap.velocity[i] = encToRadVel(i, static_cast<double>(raw));
                        snap.moving[i]   = (std::abs(snap.velocity[i]) > VELOCITY_THRESHOLD);
#endif
                        // ++counts[i];
                        // if (counts[i] > 500)
                        // {
                        // JOINT_LOG_DEBUG(
                        //     "[EC] [{}] raw={} deg={} enable={} moving={} vel={}", i, snap.raws[i],
                        //     snap.joints[i] * RAD2DEG, snap.enabled[i], snap.moving[i], snap.velocity[i] * RAD2DEG
                        // );
                        //     counts[i] = 0;
                        // }
                    }

                // 4. 所有轴更新完成后，原子切换缓冲区
                swapBuffers();

                // 5. 处理命令队列
                MotorCommand cmd;
                if (cmd_queue_.pop(cmd)) processCommand(cmd);
                for (uint i = 0; i < axis_count_ && i < MAX_AXES; ++i)
                    if (decel_[i].active) applyDeceleration(i);

                if (mgr_)
                {
                    mgr_->fillCommand(cmd);
                    if (cmd.type == MotorCommand::MOVE)
                        for (uint i = 0; i < axis_count_ && i < MAX_AXES; ++i)
                            if (cmd.mask[i])
                            {
                                *axes_[i]->target_position = radToEnc(i, cmd.joints[i]);
                                JOINT_LOG_DEBUG(
                                    "[EC] Moving joint {} to {} ({:.4f} deg), cur {} ({:.4f} deg), vel {:.4f} deg/s", i,
                                    *axes_[i]->target_position, cmd.joints[i] * RAD2DEG, snap.raws[i],
                                    snap.joints[i] * RAD2DEG, snap.velocity[i] * RAD2DEG
                                );
                            }
                }

                for (auto& p : power_ctrls_) p->onCycle();
            }
        );

        JOINT_LOG_INFO("[EC] Initialized successfully.");
        return SUCCESS;
    }
    catch (const std::exception& e)
    {
        JOINT_LOG_ERROR("[EC] Failed to init: {}!", e.what());
        last_error_ = ERR_BUS_INIT_FAIL;
        return ERR_BUS_INIT_FAIL;
    }
}

uint32_t EtherCATAdapter::start()
{
    try
    {
        JOINT_LOG_INFO("[EC] EtherCAT starting ...");

        // 启动一个等待线程，专门处理 task_->wait() 阻塞
        wait_thread_ = std::thread(
            [this]()
            {
                init();
                JOINT_LOG_INFO("[EC] Waiting for EtherCAT task ...");
                task_->start();
                task_->wait(); // 阻塞在这里
                task_->release();
                task_.reset();
                JOINT_LOG_INFO("[EC] EtherCAT task exited.");
            }
        );
        return SUCCESS;
    }
    catch (const std::exception& e)
    {
        JOINT_LOG_ERROR("[EC] Failed to start: {}!", e.what());
        running_    = false;
        last_error_ = ERR_BUS_START_FAIL;
        return ERR_BUS_START_FAIL;
    }
}

uint32_t EtherCATAdapter::close()
{
    if (!running_.load()) return SUCCESS;
    JOINT_LOG_INFO("[EC] Closing...");

    mgr_ = nullptr;
    // First stop all motion
    std::vector<bool> moving;
    isMoving(moving);
    MotorCommand cmd;
    cmd.type = MotorCommand::STOP;
    cmd.mask.fill(false);
    bool any_moving = false;
    for (uint i = 0; i < moving.size() && i < MAX_AXES; ++i)
        if (moving[i])
        {
            any_moving  = true;
            cmd.mask[i] = true;
        }
    if (any_moving) pushCommand(cmd);
    else JOINT_LOG_INFO("[EC] All axes are already stopped.");
    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (any_moving && running_.load())
    {
        if (std::chrono::steady_clock::now() > deadline)
        {
            JOINT_LOG_ERROR("[EC] Timeout waiting for stop motion!");
            break;
        }
        isMoving(moving);
        any_moving = false;
        for (uint i = 0; i < moving.size() && i < MAX_AXES; ++i)
            if (moving[i])
            {
                any_moving = true;
                break;
            }
        if (!any_moving)
        {
            JOINT_LOG_INFO("[EC] ALL axis motion stopped!");
            break;
        }
        std::this_thread::sleep_for(std::chrono::microseconds(100));
    }

    // Then turn off power
    std::vector<bool> enabled;
    getPower(enabled);
    cmd.type = MotorCommand::POWER_OFF;
    cmd.mask.fill(false);
    bool any_enabled = false;
    for (uint i = 0; i < enabled.size() && i < MAX_AXES; ++i)
        if (enabled[i])
        {
            any_enabled = true;
            cmd.mask[i] = true;
        }
    if (any_enabled) pushCommand(cmd);
    else JOINT_LOG_INFO("[EC] All motors are already disabled.");
    deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (any_enabled && running_.load())
    {
        if (std::chrono::steady_clock::now() > deadline)
        {
            JOINT_LOG_ERROR("[EC] Timeout waiting for disable!");
            break;
        }
        getPower(enabled);
        any_enabled = false;
        for (uint i = 0; i < enabled.size() && i < MAX_AXES; ++i)
            if (enabled[i])
            {
                any_enabled = true;
                break;
            }
        if (!any_enabled)
        {
            JOINT_LOG_INFO("[EC] All motors disabled!");
            break;
        }
        std::this_thread::sleep_for(std::chrono::microseconds(100));
    }

    running_.store(false);
    if (task_)
    {
        task_->break_();
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    for (auto* sdo : sdo_zombies_) delete_sdo(sdo);
    sdo_zombies_.clear();

    if (wait_thread_.joinable()) wait_thread_.join();

    axes_.clear();
    power_ctrls_.clear();

    JOINT_LOG_INFO("[EC] EtherCAT closed.");
    return SUCCESS;
}

void EtherCATAdapter::initScales()
{
    JOINT_LOG_INFO("[EC] Initializing scale factors...");
    enc_to_rad_.resize(joints_offset_.size());
    rad_to_enc_.resize(joints_offset_.size());
    for (uint i = 0; i < joints_offset_.size(); ++i)
    {
        double enc_per_rev = static_cast<double>(1ull << encoder_resolutions_[i]);
        enc_to_rad_[i]     = joints_direction_[i] * 2.0 * M_PI / (enc_per_rev * reduction_ratios_[i]);
        rad_to_enc_[i]     = 1.0 / enc_to_rad_[i];

        // decel_[i].decel_rate *= (enc_per_rev * reduction_ratios_[i]) / (2.0 * M_PI);
    }
}

int32_t EtherCATAdapter::radToEnc(uint axis, double rad) const
{ return static_cast<int32_t>((rad - joints_offset_[axis]) * rad_to_enc_[axis]); }

double EtherCATAdapter::encToRad(uint axis, int32_t enc) const
{ return static_cast<double>(enc) * enc_to_rad_[axis] + joints_offset_[axis]; }

double EtherCATAdapter::encToRadVel(uint axis, double enc) const { return enc * enc_to_rad_[axis]; }

uint32_t EtherCATAdapter::readJoints(JointVector& joints, uint64_t* ts)
{
    if (!running_.load()) return ERR_BUS_NOT_OPEN;

    int read_idx     = readable_idx_.load(std::memory_order_acquire);
    const auto& snap = buffers_[read_idx];

    joints.resize(axis_count_);
    for (uint i = 0; i < axis_count_ && i < MAX_AXES; ++i)
    {
        joints(i) = snap.joints[i];
        // JOINT_LOG_DEBUG("[EC] Read joint {}: {} deg ({} enc)", i, joints(i) * RAD2DEG, snap.raws[i]);
    }

    if (ts) *ts = snap.ts;
    return SUCCESS;
}

uint32_t EtherCATAdapter::readSnap(JointSnapshot& snap)
{
    if (!running_.load()) return ERR_BUS_NOT_OPEN;

    int read_idx = readable_idx_.load(std::memory_order_acquire);
    snap         = buffers_[read_idx];

    return SUCCESS;
}

uint32_t EtherCATAdapter::zeroAxes(const std::array<bool, MAX_AXES>& mask)
{
    if (!running_.load()) return ERR_BUS_NOT_OPEN;

    JOINT_LOG_INFO("[EC] Zeroing axes...");

    auto master_state  = task_->get_master_ptr()->state();
    bool current_state = (master_state.link_up && (master_state.al_states & 0xc));
    if (!current_state)
    {
        JOINT_LOG_ERROR("[EC] Master not ready!");
        return ERR_BUS_NOT_OPEN;
    }

    JointSnapshot snap;
    readSnap(snap);

    MotorCommand cmd;
    cmd.type = MotorCommand::POWER_OFF;
    cmd.mask = mask;
    processCommand(cmd);
    bool all_disabled = false;
    std::vector<bool> enabled;
    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (running_.load() && !all_disabled)
    {
        all_disabled = true;
        getPower(enabled);
        for (uint i = 0; i < enabled.size(); ++i)
            if (mask[i] && enabled[i]) all_disabled = false;

        if (std::chrono::steady_clock::now() > deadline)
        {
            JOINT_LOG_ERROR("[EC] Wait for axis to be disabled timeout!");
            return ERR_BUS_QUEUE_FULL;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    JOINT_LOG_INFO("[EC] All masked axes has been disabled.");

    for (uint i = 0; i < axis_count_ && i < MAX_AXES && i < mask.size(); ++i)
    {
        if (!mask[i]) continue;
        JOINT_LOG_INFO("[EC] Zeroing axis {}, type: {}", i, toString(motors_type_[i]));
        switch (motors_type_[i])
        {
            case MotorType::HUAYAN:
            {
                uint16_t index = 0x4021, sub_index = 0x00;
                int32_t offset          = 0;
                ecat::sdo_request* sdo1 = nullptr;
                int ec = ecat::create_sdo(sdo1, task_.get(), i, {index, sub_index}, sizeof(offset), false);
                sdo_zombies_.push_back(sdo1);
                if (!writeSDO(sdo1, offset)) return ERR_BUS_SEND_FAIL;
                JOINT_LOG_INFO("[EC] Zero axis {}: write offset {} to 0x{:04x}.", i, offset, index);
                std::this_thread::sleep_for(std::chrono::milliseconds(10));

                index                   = 0x4023;
                uint16_t param          = 1;
                ecat::sdo_request* sdo2 = nullptr;
                ec = ecat::create_sdo(sdo2, task_.get(), i, {index, sub_index}, sizeof(param), false);
                sdo_zombies_.push_back(sdo2);
                if (!writeSDO(sdo2, param)) return ERR_BUS_SEND_FAIL;
                JOINT_LOG_INFO("[EC] Zero axis {}: write 1 to 0x{:04x}.", i, index);
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                param = 0;
                if (!writeSDO(sdo2, param)) return ERR_BUS_SEND_FAIL;
                JOINT_LOG_INFO("[EC] Zero axis {}: write 0 to 0x{:04x}.", i, index);
                std::this_thread::sleep_for(std::chrono::milliseconds(10));

                readSnap(snap);

                index  = 0x4021;
                offset = -snap.raws[i];
                if (!writeSDO(sdo1, offset)) return ERR_BUS_SEND_FAIL;
                JOINT_LOG_INFO("[EC] Zero axis {}: write offset {} to 0x{:04x}.", i, offset, index);
                std::this_thread::sleep_for(std::chrono::milliseconds(10));

                index = 0x4023;
                param = 1;
                if (!writeSDO(sdo2, param)) return ERR_BUS_SEND_FAIL;
                JOINT_LOG_INFO("[EC] Zero axis {}: write 1 to 0x{:04x}.", i, index);
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                param = 0;
                if (!writeSDO(sdo2, param)) return ERR_BUS_SEND_FAIL;
                JOINT_LOG_INFO("[EC] Zero axis {}: write 0 to 0x{:04x}.", i, index);
                std::this_thread::sleep_for(std::chrono::milliseconds(10));

                index                   = 0x4010;
                uint32_t param3         = 1;
                ecat::sdo_request* sdo3 = nullptr;
                ec = ecat::create_sdo(sdo3, task_.get(), i, {index, sub_index}, sizeof(param3), false);
                sdo_zombies_.push_back(sdo3);
                if (!writeSDO(sdo3, param3)) return ERR_BUS_SEND_FAIL;
                JOINT_LOG_INFO("[EC] Zero axis {}: write 1 to 0x{:04x} (Save to Flash).", i, index);
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                param3 = 0;
                if (!writeSDO(sdo3, param3)) return ERR_BUS_SEND_FAIL;
                JOINT_LOG_INFO("[EC] Zero axis {}: write 0 to 0x{:04x} (Save to Flash).", i, index);
                break;
            }
            case MotorType::YIYOU:
            {
                axes_[i]->mode = 6;
                JOINT_LOG_INFO("[EC] Zero axis {}: set mode of operation to 6.", i);
                axes_[i]->home_mode = true;
                std::this_thread::sleep_for(std::chrono::milliseconds(200));
                JOINT_LOG_INFO("[EC] Zero axis {}: get mode of operation {}.", i, *axes_[i]->mode_of_operation_display);
                *axes_[i]->control_word = 0x10;
                JOINT_LOG_INFO("[EC] Zero axis {}: set control word to 0x10.", i);
                std::this_thread::sleep_for(std::chrono::milliseconds(200));
                JOINT_LOG_INFO("[EC] Zero axis {}: get control word 0x{:02x}.", i, *axes_[i]->control_word);

                uint16_t index = 0x2130, sub_index = 0x00;
                int8_t param3           = 1;
                ecat::sdo_request* sdo3 = nullptr;
                int ec = ecat::create_sdo(sdo3, task_.get(), i, {index, sub_index}, sizeof(param3), false);
                sdo_zombies_.push_back(sdo3);
                if (!writeSDO(sdo3, param3)) return ERR_BUS_SEND_FAIL;
                JOINT_LOG_INFO(
                    "[EC] Zero axis {}: write {} to 0x{:04x}. state: {}", i, param3, index,
                    static_cast<int>(sdo3->state())
                );
                // std::this_thread::sleep_for(std::chrono::milliseconds(200));
                // param3 = 0;
                // if (!readSDO(sdo3, param3)) return ERR_BUS_SEND_FAIL;
                // JOINT_LOG_INFO("[EC] read param: {} from index: 0x{:04x} sub: {}", param3, index, sub_index);
                // std::this_thread::sleep_for(std::chrono::milliseconds(5000));
                axes_[i]->home_mode     = false;
                axes_[i]->mode          = 8;
                power_ctrls_[i]->enable = true;
                break;
            }
            case MotorType::TAIHU:
            {
                uint16_t index = 0x607c, sub_index = 0x00;
                ecat::sdo_request* sdo = nullptr;
                int32_t param;
                int ec = ecat::create_sdo(sdo, task_.get(), i, {index, sub_index}, sizeof(param), false);
                sdo_zombies_.push_back(sdo);
                if (!readSDO(sdo, param)) return ERR_BUS_SEND_FAIL;
                JOINT_LOG_INFO("[EC] read param: {} from index: 0x{:04x} sub: {}", param, index, sub_index);

                param = snap.raws[i] + param;
                if (!writeSDO(sdo, param)) return ERR_BUS_SEND_FAIL;
                JOINT_LOG_INFO("[EC] Zero axis {}: write raw {} to 0x{:04x}.", i, param, index);
                break;
            }
            case MotorType::LVDI:
            {
                uint16_t index = 0x2101, sub_index = 0x00;
                uint32_t param         = 1;
                ecat::sdo_request* sdo = nullptr;
                int ec = ecat::create_sdo(sdo, task_.get(), i, {index, sub_index}, sizeof(param), false);
                sdo_zombies_.push_back(sdo);
                if (!writeSDO(sdo, param)) return ERR_BUS_SEND_FAIL;
                JOINT_LOG_INFO("[EC] Zero axis {}: write 1 to 0x{:04x}.", i, index);
                std::this_thread::sleep_for(std::chrono::milliseconds(10));

                param = 0;
                if (!writeSDO(sdo, param)) return ERR_BUS_SEND_FAIL;
                JOINT_LOG_INFO("[EC] Zero axis {}: write 0 to 0x{:04x}.", i, index);
                break;
            }
            case MotorType::UNKNOWN:
                JOINT_LOG_INFO("[EC] Zero axis {}: unknown motor type", i);
                break;
        }
        JOINT_LOG_INFO("[EC] Axis {} zeroed", i);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return SUCCESS;
}

uint32_t EtherCATAdapter::getPower(std::vector<bool>& enabled)
{
    if (!running_.load()) return ERR_BUS_NOT_OPEN;

    int read_idx              = readable_idx_.load(std::memory_order_acquire);
    const JointSnapshot& snap = buffers_[read_idx];

    enabled.resize(axis_count_);
    for (uint i = 0; i < axis_count_ && i < MAX_AXES; ++i) enabled[i] = snap.enabled[i];

    return SUCCESS;
}

uint32_t EtherCATAdapter::isMoving(std::vector<bool>& moving)
{
    if (!running_.load()) return ERR_BUS_NOT_OPEN;

    int read_idx              = readable_idx_.load(std::memory_order_acquire);
    const JointSnapshot& snap = buffers_[read_idx];

    moving.resize(axis_count_);
    for (uint i = 0; i < axis_count_ && i < MAX_AXES; ++i)
    {
        // JOINT_LOG_INFO("[{}] isMoving: {}", i, snap.moving[i]);
        moving[i] = snap.moving[i];
    }
    return SUCCESS;
}

uint32_t EtherCATAdapter::pushCommand(const MotorCommand& cmd)
{
    JOINT_LOG_INFO("[EC] Pushing new command: {}", toString(cmd.type));
    if (!running_.load()) return ERR_BUS_NOT_OPEN;

    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (running_.load())
    {
        if (cmd_queue_.push(cmd))
        {
            JOINT_LOG_INFO("[EC] Pushed command: {}", toString(cmd.type));
            return SUCCESS;
        }
        if (std::chrono::steady_clock::now() > deadline)
        {
            JOINT_LOG_ERROR("[EC] Command queue full!");
            return ERR_BUS_QUEUE_FULL;
        }
        std::this_thread::sleep_for(std::chrono::microseconds(100));
    }

    JOINT_LOG_ERROR("[EC] Push command failed!");
    return ERR_BUS_SEND_FAIL;
}

void EtherCATAdapter::processCommand(const MotorCommand& cmd)
{
    switch (cmd.type)
    {
        case MotorCommand::POWER_ON:
            JOINT_LOG_INFO("[EC] Power ON command.");
            for (size_t i = 0; i < axis_count_ && i < MAX_AXES; ++i)
                if (cmd.mask[i]) power_ctrls_[i]->enable = true;
            break;

        case MotorCommand::POWER_OFF:
            JOINT_LOG_INFO("[EC] Power OFF command.");
            for (size_t i = 0; i < axis_count_ && i < MAX_AXES; ++i)
                if (cmd.mask[i]) power_ctrls_[i]->enable = false;
            break;

        case MotorCommand::STOP:
            JOINT_LOG_INFO("[EC] Stopping axes...");
            for (size_t i = 0; i < axis_count_ && i < MAX_AXES; ++i)
                if (cmd.mask[i]) startDeceleration(i, cmd.type);
            break;

            // case MotorCommand::MOVE:
            //     for (size_t i = 0; i < axis_count_ && i < MAX_AXES; ++i)
            //         if (cmd.mask[i]) *axes_[i]->target_position = cmd.joints[i];
            //     break;
    }
}

void EtherCATAdapter::startDeceleration(size_t i, MotorCommand::Type type)
{
    auto& d = decel_[i];

    // 急停：立即写当前位置，速度突变
    if (type == MotorCommand::STOP_ES)
    {
        *axes_[i]->target_position = *axes_[i]->position_actual_value;
        d.active                   = false;
        return;
    }

    JointSnapshot snap;
    readSnap(snap);

    if (std::abs(snap.velocity[i]) < VELOCITY_THRESHOLD)
    {
        // 已经基本静止，直接停
        *axes_[i]->target_position = *axes_[i]->position_actual_value;
        d.active                   = false;
        JOINT_LOG_INFO("[EC] Joint {}: already stopped. vel {} deg/s", i, snap.velocity[i] * RAD2DEG);
        return;
    }

    d.active    = true;
    d.speed_cmd = snap.velocity[i];
    d.direction = (snap.velocity[i] > 0);
}

bool EtherCATAdapter::applyDeceleration(size_t i)
{
    auto& d = decel_[i];
    if (!d.active) return false;

    double delta = d.decel_rate * dt_;
    d.speed_cmd += (d.direction ? -delta : delta);
    // JOINT_LOG_DEBUG("[EC] Joint {} decelerating: vel {} deg/s", i, d.speed_cmd * RAD2DEG);

    if ((d.direction && d.speed_cmd <= 0.0) || (!d.direction && d.speed_cmd >= 0.0))
    {
        *axes_[i]->target_position = *axes_[i]->position_actual_value;
        d.active                   = false;
        JOINT_LOG_INFO("[EC] Joint {}: deceleration finished.", i);
        return false;
    }

    int32_t delta_pos          = static_cast<int32_t>(std::llround(d.speed_cmd * dt_ * rad_to_enc_[i]));
    *axes_[i]->target_position = *axes_[i]->target_position + delta_pos;
    // JOINT_LOG_DEBUG("[EC] Joint {} decelerating: moving to {} enc", i, *axes_[i]->target_position);

    JOINT_LOG_DEBUG(
        "[EC] Joint {} decelerating: moving to {} ({:.4f} deg), cur {} ({:.4f} deg), vel {:.4f} deg/s", i,
        *axes_[i]->target_position, encToRad(i, *axes_[i]->target_position) * RAD2DEG, *axes_[i]->position_actual_value,
        encToRad(i, *axes_[i]->position_actual_value) * RAD2DEG, d.speed_cmd * RAD2DEG
    );

    return true;
}

} // namespace joint_driver