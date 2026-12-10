#include "rediswrapper.h"

#include <atomic>
#include <chrono>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <termios.h>
#include <unistd.h>
#include <fcntl.h>
#include <signal.h>

static constexpr int kArmId         = 3; // 与 startSubscription() 一致
static constexpr int kActionSpeedJ  = 26;
static constexpr int kActionSpeedL  = 27;
static constexpr double kLinearVel  = 0.01;              // m/s  (SpeedL 线速度)
static constexpr double kAngularVel = 0.01 * 180 / M_PI; // deg/s (SpeedL 角速度)
static constexpr double kJointVel   = 0.01;              // rad/s (SpeedJ 关节速度)
static constexpr int kRateHz        = 10;
static constexpr int kJointCount    = 3; // 按实际关节数修改
std::string kRobotName("waist");

struct MotionState
{
    std::string mode; // "speedl" / "speedj"
    std::string axis; // 例如 "x+", "0-"
    bool active = false;
    double sign = +1.0;
    int index   = 0; // speedj 时用
};

std::mutex g_mtx;
MotionState g_state;
std::atomic<bool> g_quit{false};

json buildSpeedLMsg(const std::string& axis, double sign);
json buildSpeedJMsg(int jointIdx, double sign);
bool parseAxis(const std::string& s, MotionState& state);
void txLoop(RedisWrapper& redis, const std::string& key);
std::string readLine();
void signalHandler(int);

int main(int argc, char** argv)
{
    signal(SIGINT, signalHandler);
    signal(SIGTERM, signalHandler);

    std::string key = kRobotName + "_control";
    try
    {
        RedisWrapper redis("127.0.0.1", 6379, "", 1);

        // 打印帮助
        std::cout << "SpeedJ commands: 0+ 0- 1+ 1- 2+ 2- ... (joint index +/-)\n";
        std::cout << "SpeedL commands: x+ x- y+ y- z+ z- rx+ rx- ry+ ry- rz+ rz-\n";
        std::cout << "SpeedL commands(waist): x+ x- z+ z- ry+ ry-\n";
        std::cout << "Publish to key: " << key << "\nEmpty line = stop motion,  q = quit\n\n";

        std::thread tx(txLoop, std::ref(redis), key);

        while (!g_quit.load())
        {
            std::string s = readLine();
            if (s == "q" || s == "Q") break;
            if (s.empty())
            {
                {
                    std::lock_guard<std::mutex> lk(g_mtx);
                    g_state.active = false;
                }
                std::cout << "\n[stop]\n";
                continue;
            }

            MotionState state;
            if (!parseAxis(s, state))
            {
                std::cout << "[skip] invalid: " << s << "\n";
                continue;
            }

            {
                std::lock_guard<std::mutex> lk(g_mtx);
                g_state = state;
            }
            std::cout << "\n[start] " << s << "\n";
        }
        {
            std::lock_guard<std::mutex> lk(g_mtx);
            g_state.active = false;
        }
        g_quit.store(true);
        if (tx.joinable()) tx.join();
    }
    catch (const std::exception& e)
    {
        std::cerr << "Fatal: " << e.what() << "\n";
        return 1;
    }

    return 0;
}

std::string readLine()
{
    std::string line;
    std::getline(std::cin, line);
    return line;
}

void txLoop(RedisWrapper& redis, const std::string& key)
{
    auto period = std::chrono::milliseconds(1000 / kRateHz);
    while (!g_quit.load())
    {
        MotionState snap;
        {
            std::lock_guard<std::mutex> lk(g_mtx);
            snap = g_state;
        }

        if (snap.active)
        {
            json msg;
            if (snap.mode == "speedl") msg = buildSpeedLMsg(snap.axis, snap.sign);
            else msg = buildSpeedJMsg(snap.index, snap.sign);

            if (!redis.SetJson(key, msg)) std::cerr << "[warn] set " << key << " failed\n";

            std::cout << "\r[tx] " << msg.dump() << "        " << std::flush;
        }
        std::this_thread::sleep_for(period);
    }
}

bool parseAxis(const std::string& s, MotionState& state)
{
    if (s.size() < 2) return false;
    char last = s.back();
    if (last != '+' && last != '-') return false;

    state.active = true;
    state.sign   = (last == '+') ? +1.0 : -1.0;
    state.axis   = s; // 保留原字符串用于 speedl 判断

    // SpeedJ: 数字 + 符号
    std::string head = s.substr(0, s.size() - 1);
    try
    {
        state.index = std::stoi(head);
        state.mode  = "speedj";
        return true; // speedj
    }
    catch (...)
    {
        state.index = -1;
        state.mode  = "speedl";
        return true; // speedl (名字形式)
    }
}

json buildSpeedJMsg(int idx, double sign)
{
    std::vector<double> speeds(kJointCount, 0.0);
    if (idx >= 0 && idx < kJointCount) speeds[idx] = sign * kJointVel;

    static uint count = 0;
    json msg;
    msg["taskID"] = count++;
    msg["armID"]  = kArmId;
    msg["action"] = kActionSpeedJ;
    msg["params"] = {{"joint_speed", speeds}};
    return msg;
}

json buildSpeedLMsg(const std::string& axis, double sign)
{
    // 默认全 0
    double vx = 0.0, vz = 0.0, vtheta = 0.0;
    double vy = 0.0, vrx = 0.0, vrz = 0.0;

    if (axis == "x+") vx = sign * kLinearVel;
    else if (axis == "x-") vx = sign * kLinearVel;
    else if (axis == "y+") vy = sign * kLinearVel;
    else if (axis == "y-") vy = sign * kLinearVel;
    else if (axis == "z+") vz = sign * kLinearVel;
    else if (axis == "z-") vz = sign * kLinearVel;
    else if (axis == "rx+") vrx = sign * kAngularVel;
    else if (axis == "rx-") vrx = sign * kAngularVel;
    else if (axis == "ry+") vtheta = sign * kAngularVel;
    else if (axis == "ry-") vtheta = sign * kAngularVel;
    else if (axis == "rz+") vrz = sign * kAngularVel;
    else if (axis == "rz-") vrz = sign * kAngularVel;

    static uint count = 0;
    json msg;
    msg["taskID"] = count++;
    msg["armID"]  = kArmId;
    msg["action"] = kActionSpeedL;
    msg["params"] = {{"vx", vx}, {"vz", vz}, {"vtheta", vtheta}};
    return msg;
}

void signalHandler(int)
{
    std::cout << "Signal received, stopping..." << std::endl;
    g_quit.store(true);
}