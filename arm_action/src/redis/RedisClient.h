#pragma once
#include <hiredis/hiredis.h>
#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <string>
#include <vector>

class RedisClient {
public:
  static RedisClient &getInstance();
  static RedisClient &getInstance_vision();
  bool connect(const std::string &host, int port,
               const std::string &password = "");
  void set(const std::string &key, const std::string &value);
  std::string get(const std::string &key);
  std::string lrange(const std::string &key, int start, int end);

  bool ensureKeyspaceNotificationEnabled();
  bool subscribeKeyspaceEvents(
      const std::vector<std::string> &keys,
      const std::function<void(const std::string &, const std::string &)> &onMessage,
      const std::function<bool()> &shouldStop, int timeoutMs = 1000);
  redisContext *createAuthenticatedContext() const;

  ~RedisClient();

private:
  RedisClient() = default;
  redisContext *context_ = nullptr;
  bool authenticate(const std::string &password);
  std::shared_mutex redisMutex; // 支持共享/独占锁

  std::string host_;
  int port_ = 0;
  std::string password_;
  mutable std::mutex keyspaceCfgMutex_;
  std::atomic<bool> keyspaceReady_{false};
};