#ifndef JOINT_DRIVER_UTILS_LOGGER_H
#define JOINT_DRIVER_UTILS_LOGGER_H

#include <iostream>
#include <fstream>
#include <string>
#include <vector>
#include <chrono>
#include <thread>
#include <mutex>
#include <queue>
#include <atomic>
#include <condition_variable>
#include <iomanip>
#include <sstream>
#include <ctime>
#include <filesystem>
#include <algorithm>
#include <cstring>
#include <fmt/format.h>

namespace fs = std::filesystem;

namespace joint_driver
{

// ANSI 颜色代码
#define COLOR_RESET "\033[0m"
#define COLOR_DEBUG "\033[36m" // 青色
#define COLOR_INFO "\033[32m"  // 绿色
#define COLOR_WARN "\033[33m"  // 黄色
#define COLOR_ERROR "\033[31m" // 红色

enum class LogLevel
{
    DEBUG = 0,
    INFO  = 1,
    WARN  = 2,
    ERROR = 3
};

// 日志配置
struct LogConfig
{
    std::string base_path   = "/var/tmp/AGILogs"; // 根目录
    std::string module_name = "JointDriver";      // 模块名
    LogLevel min_level      = LogLevel::INFO;     // 最低输出级别
    bool debug_mode         = false;              // 调试模式

    size_t max_file_size  = 2 * 1024 * 1024;   // 单文件最大 2MB
    size_t max_total_size = 100 * 1024 * 1024; // 总日志最大 100MB
    size_t min_free_space = 100 * 1024 * 1024; // 最小剩余空间 100MB
};

class Logger
{
public:
    static Logger& instance()
    {
        static Logger instance;
        return instance;
    }

    static void init(const LogConfig& config = LogConfig()) { instance().start(config); }

    static void setEnabled(bool enabled) { instance().enable_.store(enabled); }

    static void setup(const std::string& path = "./logs", bool debug = false)
    {
        auto& inst = instance();
        LogConfig cfg;
        {
            std::lock_guard<std::mutex> lock(inst.start_mutex_);
            cfg            = inst.config_;
            cfg.base_path  = path;
            cfg.debug_mode = debug;
        }
        inst.start(cfg);
        inst.push(
            LogLevel::WARN, __FILE__, __LINE__,
            std::string("New file path: " + path) + std::string(", Debug mode ") + (debug ? "ENABLED" : "DISABLED")
        );
    }

    static void setPath(const std::string& path)
    {
        auto& inst = instance();
        LogConfig cfg;
        {
            std::lock_guard<std::mutex> lock(inst.start_mutex_);
            if (inst.config_.base_path == path) return;
            cfg           = inst.config_;
            cfg.base_path = path;
        }
        inst.start(cfg);
        inst.push(LogLevel::WARN, __FILE__, __LINE__, std::string("New file path: " + path));
    }

    static void setDebugMode(bool debug)
    {
        auto& inst              = instance();
        inst.config_.debug_mode = debug;
        inst.config_.min_level  = debug ? LogLevel::DEBUG : LogLevel::INFO;
        inst.push(LogLevel::INFO, __FILE__, __LINE__, std::string("Debug mode ") + (debug ? "ENABLED" : "DISABLED"));
    }

    static bool isReady() { return instance().initialized_.load(); }

    // 核心日志接口 - 支持 std::format 格式化
    template <typename... Args>
    static void log(LogLevel level, const char* file, int line, fmt::format_string<Args...> fmt, Args&&... args)
    {
        auto& inst = instance();
        if (!inst.enable_.load()) return;
        if (!inst.initialized_.load()) inst.start(LogConfig()); // 懒加载
        std::string msg = fmt::format(fmt, std::forward<Args>(args)...);
        inst.push(level, file, line, msg);
    }

private:
    Logger() : running_(false), initialized_(false), current_file_size_(0) {}
    ~Logger() { shutdown(); }

    // 禁止拷贝
    Logger(const Logger&)            = delete;
    Logger& operator=(const Logger&) = delete;

    void start(const LogConfig& config)
    {
        std::lock_guard<std::mutex> lock(start_mutex_);
        bool path_changed = (config.base_path != config_.base_path);
        config_           = config;
        if (initialized_.load())
        {
            if (path_changed)
            {
                std::lock_guard<std::mutex> qlock(mutex_);
                if (current_log_file_.is_open()) current_log_file_.close();
                createLogDirectory();
            }
            return;
        }

        try
        {
            createLogDirectory();
            checkStorageAndCleanup();
            worker_ = std::thread(&Logger::processQueue, this);
            running_.store(true);
            file_ok_.store(true);
        }
        catch (const std::exception& e)
        {
            std::cerr << "[WARN] Logger file init failed, console only: " << e.what() << std::endl;
            running_.store(false);
            file_ok_.store(false);
        }
        initialized_.store(true);
        push(
            LogLevel::INFO, __FILE__, __LINE__,
            "Logger initialized - Module: " + config_.module_name + ", Level: " + levelToString(config_.min_level) +
                ", Debug: " + (config_.debug_mode ? "ON" : "OFF") + ", File: " + (file_ok_.load() ? "ON" : "OFF")
        );
    }

    void push(LogLevel level, const char* file, int line, const std::string& message)
    {
        if (level < config_.min_level) return;

        // 格式化消息
        std::string formatted = formatMessage(level, file, line, message);

        // worker 未运行（初始化失败/已 shutdown）：直接同步输出终端，不入队
        if (!running_.load())
        {
            std::cout << colorize(formatted) << std::endl;
            return;
        }
        // 入队列（非阻塞）
        {
            std::lock_guard<std::mutex> lock(mutex_);
            queue_.push(formatted);
        }
        cv_.notify_one();
    }

    void shutdown()
    {
        if (!running_.load()) return;

        log(LogLevel::INFO, __FILE__, __LINE__, "Logger out.");
        {
            std::lock_guard<std::mutex> lock(mutex_);
            running_.store(false);
        }
        cv_.notify_one();

        if (worker_.joinable()) worker_.join();
        if (current_log_file_.is_open()) current_log_file_.close();
        initialized_.store(false);
    }

    void createLogDirectory()
    {
        auto now          = std::chrono::system_clock::now();
        std::time_t now_c = std::chrono::system_clock::to_time_t(now);
        std::tm tm_buf;
        localtime_r(&now_c, &tm_buf);

        std::ostringstream year_month_ss;
        year_month_ss << std::put_time(&tm_buf, "%Y-%m");
        current_year_month_ = year_month_ss.str();

        // 目录结构：base_path/module_name/year_month/
        log_dir_ = fs::path(config_.base_path) / config_.module_name / current_year_month_;

        std::error_code ec;
        fs::create_directories(log_dir_, ec);

        if (ec)
        {
            // 备用方案：临时目录
            log_dir_ = fs::temp_directory_path() / "logs_fallback" / config_.module_name / current_year_month_;
            fs::create_directories(log_dir_, ec);
            if (ec) { throw std::runtime_error("Failed to create log directory: " + ec.message()); }
            std::cerr << "[WARNING] Using fallback log directory: " << log_dir_ << std::endl;
        }

        updateLogFilePath();
    }

    void updateLogFilePath()
    {
        auto now          = std::chrono::system_clock::now();
        std::time_t now_c = std::chrono::system_clock::to_time_t(now);
        std::tm tm_buf;
        localtime_r(&now_c, &tm_buf);

        std::ostringstream filename_ss;
        filename_ss << std::put_time(&tm_buf, "%Y-%m-%d");
        current_log_path_ = log_dir_ / (filename_ss.str() + ".log");
    }

    bool needRotate()
    {
        if (!fs::exists(current_log_path_)) return true;

        try
        {
            auto file_size     = fs::file_size(current_log_path_);
            current_file_size_ = file_size;
            return file_size >= config_.max_file_size;
        }
        catch (...)
        {
            return false;
        }
    }

    void rotateLogFile()
    {
        if (current_log_file_.is_open()) current_log_file_.close();

        // 重命名当前文件为带时间戳的备份
        if (fs::exists(current_log_path_))
        {
            auto now       = std::chrono::system_clock::now();
            auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();

            fs::path backup_path = current_log_path_;
            backup_path += "." + std::to_string(timestamp) + ".bak";
            fs::rename(current_log_path_, backup_path);
        }

        // 重新打开新文件
        current_log_file_.open(current_log_path_, std::ios::out | std::ios::app);
        current_file_size_ = 0;
    }

    void checkStorageAndCleanup()
    {
        try
        {
            // 计算总日志大小
            size_t total_size = calculateTotalLogSize();

            // 检查磁盘空间
            auto space        = fs::space(log_dir_);
            bool need_cleanup = (space.available < config_.min_free_space) || (total_size > config_.max_total_size);

            if (need_cleanup) cleanupOldLogs();
        }
        catch (const std::exception& e)
        {
            std::cerr << "[ERROR] Storage check failed: " << e.what() << std::endl;
        }
    }

    size_t calculateTotalLogSize()
    {
        size_t total      = 0;
        fs::path log_root = fs::path(config_.base_path) / config_.module_name;

        if (!fs::exists(log_root)) return 0;

        try
        {
            for (const auto& entry : fs::recursive_directory_iterator(log_root))
                if (entry.is_regular_file() && entry.path().extension() == ".log") total += entry.file_size();
        }
        catch (...)
        {
        }

        return total;
    }

    void cleanupOldLogs()
    {
        std::vector<std::pair<fs::path, std::time_t>> log_files;
        fs::path log_root = fs::path(config_.base_path) / config_.module_name;

        if (!fs::exists(log_root)) return;

        try
        {
            for (const auto& entry : fs::recursive_directory_iterator(log_root))
                if (entry.is_regular_file() && entry.path().extension() == ".log")
                {
                    auto ftime = fs::last_write_time(entry.path());
                    auto sctp  = std::chrono::time_point_cast<std::chrono::system_clock::duration>(
                        ftime - fs::file_time_type::clock::now() + std::chrono::system_clock::now()
                    );
                    auto time_t = std::chrono::system_clock::to_time_t(sctp);
                    log_files.push_back({entry.path(), time_t});
                }
        }
        catch (...)
        {
        }

        // 按修改时间排序（最旧在前）
        std::sort(log_files.begin(), log_files.end(), [](const auto& a, const auto& b) { return a.second < b.second; });

        // 删除最旧的日志文件，直到满足条件
        for (const auto& [path, _] : log_files)
        {
            auto space        = fs::space(log_dir_);
            size_t total_size = calculateTotalLogSize();

            if (space.available >= config_.min_free_space && total_size <= config_.max_total_size) { break; }

            try
            {
                std::cout << "[INFO] Removing old log: " << path.filename() << std::endl;
                fs::remove(path);
            }
            catch (...)
            {
            }
        }
    }

    std::string formatMessage(LogLevel level, const char* file, int line, const std::string& message)
    {
        auto now = std::chrono::system_clock::now();
        auto ms  = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;

        std::time_t now_c = std::chrono::system_clock::to_time_t(now);
        std::tm tm_buf;
        localtime_r(&now_c, &tm_buf);

        std::ostringstream oss;
        oss << std::put_time(&tm_buf, "%Y-%m-%d %H:%M:%S") << "." << std::setfill('0') << std::setw(3) << ms.count()
            << " [" << levelToString(level) << "] "
            << "[" << fs::path(file).filename().string() << ":" << line << "] " << message;

        return oss.str();
    }

    std::string levelToString(LogLevel level)
    {
        switch (level)
        {
            case LogLevel::DEBUG:
                return "DEBUG";
            case LogLevel::INFO:
                return "INFO";
            case LogLevel::WARN:
                return "WARN";
            case LogLevel::ERROR:
                return "ERROR";
            default:
                return "UNKN";
        }
    }

    const char* getColor(LogLevel level)
    {
        switch (level)
        {
            case LogLevel::DEBUG:
                return COLOR_DEBUG;
            case LogLevel::INFO:
                return COLOR_INFO;
            case LogLevel::WARN:
                return COLOR_WARN;
            case LogLevel::ERROR:
                return COLOR_ERROR;
            default:
                return COLOR_RESET;
        }
    }

    LogLevel parseLevel(const std::string& msg)
    {
        if (msg.find("[DEBUG]") != std::string::npos) return LogLevel::DEBUG;
        if (msg.find("[INFO]") != std::string::npos) return LogLevel::INFO;
        if (msg.find("[WARN]") != std::string::npos) return LogLevel::WARN;
        if (msg.find("[ERROR]") != std::string::npos) return LogLevel::ERROR;
        return LogLevel::INFO;
    }

    std::string colorize(const std::string& msg)
    {
        LogLevel level        = parseLevel(msg);
        std::string level_str = levelToString(level);
        std::string out       = msg;
        size_t pos            = out.find(level_str);
        if (pos != std::string::npos)
            out.replace(pos, level_str.length(), std::string(getColor(level)) + level_str + COLOR_RESET);
        return out;
    }

    void processQueue()
    {
        while (running_.load() || !queue_.empty())
        {
            std::unique_lock<std::mutex> lock(mutex_);
            cv_.wait_for(lock, std::chrono::milliseconds(100), [this] { return !queue_.empty() || !running_.load(); });
            if (queue_.empty() && !running_.load()) break;

            // 批量取出所有消息（而不是一条一条处理）
            std::queue<std::string> batch;
            batch.swap(queue_); // O(1) 交换，极快
            lock.unlock();      // 立即释放锁 ✅

            while (!batch.empty())
            {
                std::string msg = batch.front();
                batch.pop();

                // 输出到终端（动态添加颜色）
                std::cout << colorize(msg) << std::endl;
                if (!file_ok_.load()) continue;
                // 写入文件
                try
                {
                    // 检查日期变化，需要重新创建目录和文件
                    checkDateRotation();

                    // 检查文件大小，需要轮转
                    if (needRotate()) rotateLogFile();

                    // 确保文件已打开
                    if (!current_log_file_.is_open())
                        current_log_file_.open(current_log_path_, std::ios::out | std::ios::app);

                    // 写入文件
                    if (current_log_file_.is_open())
                    {
                        current_log_file_ << msg << std::endl;
                        current_log_file_.flush();
                        current_file_size_ += msg.size() + 1;
                    }
                }
                catch (const std::exception& e)
                {
                    // 单条日志写失败不拖垮 worker：降级打 stderr，关掉坏文件下次重开
                    std::cerr << "[LOGGER-FALLBACK] " << msg << " (write failed: " << e.what() << ")" << std::endl;
                    if (current_log_file_.is_open()) current_log_file_.close();
                }
            }

            if (!running_.load()) break;
        }
    }

    void checkDateRotation()
    {
        auto now          = std::chrono::system_clock::now();
        std::time_t now_c = std::chrono::system_clock::to_time_t(now);
        std::tm tm_buf;
        localtime_r(&now_c, &tm_buf);

        std::ostringstream year_month_ss;
        year_month_ss << std::put_time(&tm_buf, "%Y-%m");
        std::string new_year_month = year_month_ss.str();

        std::ostringstream date_ss;
        date_ss << std::put_time(&tm_buf, "%Y-%m-%d");
        std::string expected_file_name = date_ss.str();

        // 检查当前文件是否匹配今天的日期
        bool need_new_file = true;

        if (current_log_file_.is_open())
        {
            std::string current_file_name = current_log_path_.stem().string();
            if (current_file_name == expected_file_name) need_new_file = false; // 日期匹配，继续使用
        }

        if (need_new_file)
        {
            // 关闭当前文件
            if (current_log_file_.is_open()) current_log_file_.close();

            // 检查月份变化（需要更新目录）
            if (new_year_month != current_year_month_)
            {
                current_year_month_ = new_year_month;
                log_dir_            = fs::path(config_.base_path) / config_.module_name / current_year_month_;

                std::error_code ec;
                fs::create_directories(log_dir_, ec);
                if (ec)
                {
                    log_dir_ = fs::temp_directory_path() / "logs_fallback" / config_.module_name / current_year_month_;
                    fs::create_directories(log_dir_, ec);
                }
            }

            // 更新文件路径
            updateLogFilePath();
            current_file_size_ = 0;
        }
    }

private:
    std::atomic<bool> enable_{true}; // 是否启用日志
    std::atomic<bool> running_{false};
    std::atomic<bool> file_ok_{false};
    std::atomic<bool> initialized_{false};
    LogConfig config_;

    std::queue<std::string> queue_;
    std::mutex mutex_, start_mutex_;
    std::condition_variable cv_;
    std::thread worker_;

    fs::path log_dir_;
    fs::path current_log_path_;
    std::ofstream current_log_file_;
    std::string current_year_month_;
    size_t current_file_size_;
};

} // namespace joint_driver

// 便捷宏定义（放在 namespace 外面）
#define JOINT_LOG_DEBUG(...) joint_driver::Logger::log(joint_driver::LogLevel::DEBUG, __FILE__, __LINE__, __VA_ARGS__)
#define JOINT_LOG_INFO(...) joint_driver::Logger::log(joint_driver::LogLevel::INFO, __FILE__, __LINE__, __VA_ARGS__)
#define JOINT_LOG_WARN(...) joint_driver::Logger::log(joint_driver::LogLevel::WARN, __FILE__, __LINE__, __VA_ARGS__)
#define JOINT_LOG_ERROR(...) joint_driver::Logger::log(joint_driver::LogLevel::ERROR, __FILE__, __LINE__, __VA_ARGS__)

#endif // JOINT_DRIVER_UTILS_LOGGER_H