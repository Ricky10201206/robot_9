#include "RedisClient.h"
#include <iostream>
#include <cstring>
#include <cerrno>

RedisClient &RedisClient::getInstance() {
  static RedisClient instance;
  return instance;
}

RedisClient &RedisClient::getInstance_vision() {
  static RedisClient instance_vision;
  return instance_vision;
}

bool RedisClient::connect(const std::string &host, int port,
                          const std::string &password) {
  host_ = host;
  port_ = port;
  password_ = password;

  context_ = redisConnect(host.c_str(), port);
  if (context_ == nullptr || context_->err) {
    if (context_) {
      std::cerr << "Redis connection error: " << context_->errstr << std::endl;
      redisFree(context_);
    } else {
      std::cerr << "Redis connection failed: can't allocate redis context."
                << std::endl;
    }
    context_ = nullptr;
    return false;
  }

  std::cout << "Connected to Redis!" << std::endl;

  // 密码认证
  if (!password.empty()) {
    if (!authenticate(password)) {
      std::cerr << "Redis authentication failed." << std::endl;
      redisFree(context_);
      context_ = nullptr;
      return false;
    }
  }

  return true;
}

redisContext *RedisClient::createAuthenticatedContext() const {
  if (host_.empty() || port_ == 0) {
    std::cerr << "Redis host/port are not configured. Cannot create authenticated context." << std::endl;
    return nullptr;
  }

  redisContext *context = redisConnect(host_.c_str(), port_);
  if (context == nullptr || context->err) {
    if (context) {
      std::cerr << "Redis subscription connection error: " << context->errstr << std::endl;
      redisFree(context);
    } else {
      std::cerr << "Redis subscription connection failed: can't allocate context." << std::endl;
    }
    return nullptr;
  }

  if (!password_.empty()) {
    redisReply *reply = static_cast<redisReply *>(redisCommand(context, "AUTH %s", password_.c_str()));
    if (reply == nullptr) {
      std::cerr << "Failed to send AUTH on subscription context." << std::endl;
      redisFree(context);
      return nullptr;
    }
    if (reply->type != REDIS_REPLY_STATUS || std::string(reply->str) != "OK") {
      std::cerr << "Redis subscription AUTH failed: " << (reply->str ? reply->str : "Unknown error") << std::endl;
      freeReplyObject(reply);
      redisFree(context);
      return nullptr;
    }
    freeReplyObject(reply);
  }

  return context;
}

bool RedisClient::ensureKeyspaceNotificationEnabled() {
  if (keyspaceReady_.load()) {
    return true;
  }

  std::lock_guard<std::mutex> lock(keyspaceCfgMutex_);
  if (keyspaceReady_.load()) {
    return true;
  }

  redisContext *context = createAuthenticatedContext();
  if (context == nullptr) {
    std::cerr << "Redis context is not initialized. Cannot enable keyspace notifications." << std::endl;
    return false;
  }

  redisReply *getReply = static_cast<redisReply *>(redisCommand(context, "CONFIG GET notify-keyspace-events"));
  if (!getReply || getReply->type != REDIS_REPLY_ARRAY || getReply->elements < 2 || !getReply->element[1] ||
      getReply->element[1]->type != REDIS_REPLY_STRING) {
    std::cerr << "Failed to query notify-keyspace-events, event-driven mode unavailable." << std::endl;
    if (getReply) {
      freeReplyObject(getReply);
    }
    redisFree(context);
    return false;
  }

  std::string current = getReply->element[1]->str ? getReply->element[1]->str : "";
  freeReplyObject(getReply);

  std::string updated = current;
  if (updated.find('K') == std::string::npos) {
    updated.push_back('K');
  }
  if (updated.find('A') == std::string::npos && updated.find('$') == std::string::npos) {
    updated.push_back('$');
  }

  if (updated != current) {
    redisReply *setReply = static_cast<redisReply *>(redisCommand(context, "CONFIG SET notify-keyspace-events %s", updated.c_str()));
    if (!setReply || setReply->type == REDIS_REPLY_ERROR) {
      std::cerr << "Failed to set notify-keyspace-events=" << updated << ", fallback to polling mode." << std::endl;
      if (setReply) {
        freeReplyObject(setReply);
      }
      redisFree(context);
      return false;
    }
    freeReplyObject(setReply);
  }

  redisFree(context);
  keyspaceReady_.store(true);
  return true;
}

bool RedisClient::subscribeKeyspaceEvents(
    const std::vector<std::string> &keys,
    const std::function<void(const std::string &, const std::string &)> &onMessage,
    const std::function<bool()> &shouldStop, int timeoutMs) {
  if (keys.empty() || !onMessage || !shouldStop || timeoutMs <= 0) {
    return false;
  }

  if (!ensureKeyspaceNotificationEnabled()) {
    return false;
  }

  redisContext *subCtx = createAuthenticatedContext();
  if (subCtx == nullptr) {
    return false;
  }

  // 为什么：即使上层用 select 轮询，redisGetReply 内部读取仍可能阻塞；
  // 给底层 socket 设 0.75s 读超时，SIGTERM/Ctrl+C 时最多多等这段时间就能醒来检查 shouldStop。
  {
    struct timeval tv;
    tv.tv_sec = 0;
    tv.tv_usec = 750000;
    if (redisSetTimeout(subCtx, tv) != REDIS_OK) {
      std::cerr << "[redis] redisSetTimeout on subscription context failed: "
                << (subCtx->errstr[0] != '\0' ? subCtx->errstr : "unknown") << std::endl;
    }
  }

  std::vector<std::string> patterns;
  patterns.reserve(keys.size());
  for (const auto &key : keys) {
    if (!key.empty()) {
      patterns.push_back("__keyspace@*__:" + key);
    }
  }
  if (patterns.empty()) {
    redisFree(subCtx);
    return false;
  }

  std::vector<const char *> argv;
  std::vector<size_t> argvlen;
  argv.reserve(patterns.size() + 1);
  argvlen.reserve(patterns.size() + 1);
  argv.push_back("PSUBSCRIBE");
  argvlen.push_back(sizeof("PSUBSCRIBE") - 1);
  for (const auto &pattern : patterns) {
    argv.push_back(pattern.c_str());
    argvlen.push_back(pattern.size());
  }

  redisReply *subReply = static_cast<redisReply *>(redisCommandArgv(subCtx, static_cast<int>(argv.size()), argv.data(), argvlen.data()));
  if (!subReply) {
    redisFree(subCtx);
    return false;
  }
  freeReplyObject(subReply);

  while (!shouldStop()) {
    fd_set readfds;
    FD_ZERO(&readfds);
    FD_SET(subCtx->fd, &readfds);

    struct timeval tv;
    tv.tv_sec = timeoutMs / 1000;
    tv.tv_usec = (timeoutMs % 1000) * 1000;

    int ready = select(subCtx->fd + 1, &readfds, nullptr, nullptr, &tv);
    if (ready < 0) {
      std::cerr << "Redis keyspace subscription select failed." << std::endl;
      redisFree(subCtx);
      return false;
    }
    if (ready == 0) {
      continue;
    }

    void *rawReply = nullptr;
    errno = 0;
    int rc = redisGetReply(subCtx, &rawReply);
    if (rc != REDIS_OK) {
      // 为什么：底层 socket 读超时不是断线，不能释放 context 后返回，否则会误杀订阅。
      const bool timed_out = (subCtx->err == REDIS_ERR_TIMEOUT) ||
                             errno == ETIMEDOUT || errno == EAGAIN || errno == EWOULDBLOCK;
      if (timed_out) {
        continue;
      }
      std::cerr << "Redis keyspace subscription recv failed: "
                << (subCtx->errstr ? subCtx->errstr : "unknown") << std::endl;
      redisFree(subCtx);
      return false;
    }
    if (!rawReply) {
      continue;
    }

    redisReply *msgReply = static_cast<redisReply *>(rawReply);
    if (msgReply->type == REDIS_REPLY_ARRAY && msgReply->elements >= 4 && msgReply->element[0] &&
        msgReply->element[0]->type == REDIS_REPLY_STRING) {
      const std::string messageType = msgReply->element[0]->str ? msgReply->element[0]->str : "";
      if (messageType == "pmessage" && msgReply->element[2] && msgReply->element[2]->type == REDIS_REPLY_STRING &&
          msgReply->element[3] && msgReply->element[3]->type == REDIS_REPLY_STRING) {
        const std::string channel = msgReply->element[2]->str ? msgReply->element[2]->str : "";
        const std::string eventType = msgReply->element[3]->str ? msgReply->element[3]->str : "";
        const std::size_t pos = channel.rfind(':');
        const std::string key = pos == std::string::npos ? channel : channel.substr(pos + 1);
        onMessage(key, eventType);
      }
    }
    freeReplyObject(msgReply);
  }

  redisFree(subCtx);
  return true;
}

bool RedisClient::authenticate(const std::string &password) {
  redisReply *reply =
      (redisReply *)redisCommand(context_, "AUTH %s", password.c_str());
  if (reply == nullptr) {
    std::cerr << "Failed to send AUTH command." << std::endl;
    return false;
  }

  if (reply->type == REDIS_REPLY_STATUS && std::string(reply->str) == "OK") {
    std::cout << "Redis authentication successful." << std::endl;
    freeReplyObject(reply);
    return true;
  } else {
    std::cerr << "Redis authentication failed: "
              << (reply->str ? reply->str : "Unknown error") << std::endl;
    freeReplyObject(reply);
    return false;
  }
}

void RedisClient::set(const std::string &key, const std::string &value) {
  std::unique_lock lock(redisMutex); // 独占锁，阻塞所有 get
  if (!context_) {
    std::cerr << "Redis context is not initialized. Cannot SET." << std::endl;
    return;
  }

  redisReply *reply = (redisReply *)redisCommand(context_, "SET %s %s",
                                                 key.c_str(), value.c_str());
  if (reply == nullptr) {
    std::cerr << "Redis SET command failed: " << context_->errstr << std::endl;
  }
  freeReplyObject(reply);
}

std::string RedisClient::get(const std::string &key) {
  std::shared_lock lock(redisMutex); // 共享锁，允许多个 get 同时进行
  if (!context_) {
    std::cerr << "Redis context is not initialized. Cannot GET." << std::endl;
    return "";
  }

  redisReply *reply =
      (redisReply *)redisCommand(context_, "GET %s", key.c_str());
  if (reply == nullptr) {
    std::cerr << "Redis GET command failed: " << context_->errstr << std::endl;
    return "";
  }

  std::string result = "";
  if (reply->type == REDIS_REPLY_STRING) {
    result = reply->str;
  } else if (reply->type == REDIS_REPLY_NIL) {
    //std::cerr << "Key not found in Redis: " << key << std::endl;
  } else {
    std::cerr << "Unexpected Redis reply type: " << reply->type << std::endl;
  }

  freeReplyObject(reply);
  return result;
}

RedisClient::~RedisClient() {
  if (context_) {
    redisFree(context_);
  }
}

std::string RedisClient::lrange(const std::string &key, int start, int end) {
  std::string result;

  // std::shared_lock lock(redisMutex);

  if (!context_) {
    // LOG_ERROR("Redis context is null. Not connected.");
    return result;
  }

  redisReply *reply = (redisReply *)redisCommand(context_, "LRANGE %s %d %d",
                                                 key.c_str(), start, end);
  if (reply == nullptr) {
    // LOG_ERROR("Failed to execute LRANGE command: connection error.");
    return result;
  }

  if (reply->type == REDIS_REPLY_ARRAY) {
    if (reply->elements > 0 && reply->element[0] &&
        reply->element[0]->type == REDIS_REPLY_STRING) {
      result = reply->element[0]->str;
    } else {
      // 数组为空或元素类型不匹配，视为无数据
      //   LOG_TRACE("Empty array or invalid element type for key: {}", key);
    }
  } else if (reply->type == REDIS_REPLY_NIL) {
    // key 不存在，属于正常情况，无需报错
    // LOG_TRACE("Key not found in Redis: {}", key);
  } else {
    // LOG_ERROR("Unexpected reply type from Redis for LRANGE command: {}",
    //   reply->type);
  }

  freeReplyObject(reply);
  return result;
}