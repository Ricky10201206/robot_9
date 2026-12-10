#include "communication/sim_adapter.h"
#include "robot_manager.h"

namespace joint_driver
{

SimAdapter::SimAdapter(const SimConfig& cfg) : cfg_(cfg), axis_count_(cfg.dof)
{

    if (cfg_.use_cur_joint)
    {
        JointSnapshot snap;
        snap.ts =
            std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch())
                .count();
        for (uint i = 0; i < axis_count_ && i < MAX_AXES; ++i) snap.joints[i] = cfg_.cur_joint[i];

        buffers_[0] = snap;
        buffers_[1] = snap;
        JOINT_LOG_INFO("[sim] Use first joint: {}", formatJoint(snap.joints));
    }
}

SimAdapter::~SimAdapter()
{
    if (!running_.load()) return;
    running_.store(false);

    if (wait_thread_.joinable()) wait_thread_.join();
};

uint32_t SimAdapter::start()
{
    if (wait_thread_.joinable()) return SUCCESS;

    running_.store(true);
    wait_thread_ = std::thread(
        [this]()
        {
            double dt         = cfg_.cycle_time_ns / 1e9;
            const auto period = std::chrono::duration<double>(dt);
            auto next         = std::chrono::steady_clock::now() + period;
            while (running_.load())
            {
                if (!mgr_)
                {
                    std::this_thread::sleep_until(next);
                    next += period;
                    continue;
                }

                MotorCommand cmd;
                mgr_->fillCommand(cmd);
                if (cmd.type == MotorCommand::MOVE)
                {
                    int write_idx = getWriteIdx();
                    auto& snap    = buffers_[write_idx];
                    snap.ts       = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                        std::chrono::system_clock::now().time_since_epoch()
                    )
                                        .count();
                    for (uint i = 0; i < axis_count_ && i < MAX_AXES; ++i)
                        if (cmd.mask[i])
                        {
                            snap.joints[i]  = cmd.joints[i];
                            snap.enabled[i] = true;
                            // JOINT_LOG_DEBUG("[sim] Moving joint {} to {:.4f} deg", i, cmd.joints[i] * RAD2DEG);
                        }
                    swapBuffers();
                }

                std::this_thread::sleep_until(next);
                next += period;
            }
        }
    );
    return SUCCESS;
};

uint32_t SimAdapter::readJoints(JointVector& joints, uint64_t* ts)
{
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

uint32_t SimAdapter::getPower(std::vector<bool>& enabled)
{
    enabled.resize(axis_count_);
    for (uint i = 0; i < axis_count_ && i < MAX_AXES; ++i)
    {
        // JOINT_LOG_INFO("[{}] isMoving: {}", i, snap.moving[i]);
        enabled[i] = true;
    }
    return SUCCESS;
};

uint32_t SimAdapter::isMoving(std::vector<bool>& moving)
{
    moving.resize(axis_count_);
    for (uint i = 0; i < axis_count_ && i < MAX_AXES; ++i)
    {
        // JOINT_LOG_INFO("[{}] isMoving: {}", i, snap.moving[i]);
        moving[i] = false;
    }
    return false;
}

} // namespace joint_driver