#pragma once

#include <spdlog/spdlog.h>
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/sinks/daily_file_sink.h>
#include <memory>
#include <string>
#include <filesystem>
#include <iostream>

// 确保TRACE级别日志能编译
#ifndef SPDLOG_ACTIVE_LEVEL
#define SPDLOG_ACTIVE_LEVEL SPDLOG_LEVEL_TRACE
#endif

class Logger {
public:
    static void init() {
        try {
            // 创建logs目录（如果不存在）
            std::filesystem::create_directory("strategy_logs");

            // 控制台sink，级别为INFO
            auto console_sink = std::make_shared<spdlog::sinks::stdout_color_sink_mt>();
            console_sink->set_level(spdlog::level::info);
            console_sink->set_pattern("[%Y-%m-%d %H:%M:%S.%e] [%t] [%^%l%$] %v");

            // 每日文件sink，级别为trace，追加写入
            auto file_sink = std::make_shared<spdlog::sinks::daily_file_sink_mt>(
                get_log_file_name(), 0, 0, false, 5);
            file_sink->set_level(spdlog::level::info);
            file_sink->set_pattern("[%Y-%m-%d %H:%M:%S.%e] [%t] [%l] [%s:%#] %v");

            // 创建logger并添加sinks
            std::vector<spdlog::sink_ptr> sinks{console_sink, file_sink};
            auto logger = std::make_shared<spdlog::logger>("multi_sink", sinks.begin(), sinks.end());
            
            // 设置logger的最低级别为trace
            logger->set_level(spdlog::level::trace);
            
            // 注册为默认logger
            spdlog::set_default_logger(logger);
            spdlog::flush_on(spdlog::level::trace); // 更频繁地刷新
            
            spdlog::info("Logger initialized successfully");
        } catch (const spdlog::spdlog_ex& ex) {
            std::cerr << "Log initialization failed: " << ex.what() << std::endl;
            throw;
        } catch (const std::exception& ex) {
            std::cerr << "Initialization error: " << ex.what() << std::endl;
            throw;
        }
    }

    static std::string get_log_file_name() {
        time_t now = time(nullptr);
        tm *ltm = localtime(&now);
        char buffer[80];
        strftime(buffer, sizeof(buffer), "strategy_logs/log.log", ltm);
        return buffer;
    }
};

// 使用SPDLOG_LOGGER_CALL宏确保正确的文件和行号
#define LOG_TRACE(...)    SPDLOG_LOGGER_CALL(spdlog::default_logger_raw(), spdlog::level::trace, __VA_ARGS__)
#define LOG_DEBUG(...)    SPDLOG_LOGGER_CALL(spdlog::default_logger_raw(), spdlog::level::debug, __VA_ARGS__)
#define LOG_INFO(...)     SPDLOG_LOGGER_CALL(spdlog::default_logger_raw(), spdlog::level::info, __VA_ARGS__)
#define LOG_WARN(...)     SPDLOG_LOGGER_CALL(spdlog::default_logger_raw(), spdlog::level::warn, __VA_ARGS__)
#define LOG_ERROR(...)    SPDLOG_LOGGER_CALL(spdlog::default_logger_raw(), spdlog::level::err, __VA_ARGS__)
#define LOG_CRITICAL(...) SPDLOG_LOGGER_CALL(spdlog::default_logger_raw(), spdlog::level::critical, __VA_ARGS__)