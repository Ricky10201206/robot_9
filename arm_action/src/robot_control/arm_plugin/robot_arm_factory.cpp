#include "arm_plugin/robot_arm_factory.h"

#include "global_config/global_config.h"
#include "logger.h"

#include <stdexcept>

RobotArmFactory &RobotArmFactory::instance() 
{
  static RobotArmFactory factory;
  return factory;
}

void RobotArmFactory::registerPlugin(const std::string &name,
                                     RobotArmCreator creator) 
{
  std::lock_guard<std::mutex> lock(mutex_);
  creators_[name] = std::move(creator);
  LOG_INFO("[RobotArmFactory] registered backend: {}", name);
}

std::unique_ptr<RobotInterface> RobotArmFactory::create() 
{
  auto &factory = instance();
  std::lock_guard<std::mutex> lock(factory.mutex_);

  const std::string &backend = GlobalConfig::config.arm_backend;
  auto it = factory.creators_.find(backend);
  if (it == factory.creators_.end()) 
  {
    LOG_ERROR("[RobotArmFactory] backend unavailable: '{}'", backend);
    throw std::runtime_error("arm backend unavailable: " + backend +
                             " (plugin not linked or name mismatch)");
  }

  auto robot = it->second();
  if (!robot) 
  {
    throw std::runtime_error("arm backend create returned null: " + backend);
  }
  LOG_INFO("[RobotArmFactory] using backend: {}", backend);
  return robot;
}

std::vector<std::string> RobotArmFactory::registeredBackends() 
{
  auto &factory = instance();
  std::lock_guard<std::mutex> lock(factory.mutex_);
  std::vector<std::string> names;
  names.reserve(factory.creators_.size());
  for (const auto &kv : factory.creators_) 
  {
    names.push_back(kv.first);
  }
  return names;
}
