# JointDriver 2026-10-23 修改与缺陷记录

## 0. 基本信息

| 项 | 内容 |
|---|---|
| 日期 | 2026-10-23 |
| 工程 | `/home/niic/Projects/JointDriver` |
| 相关工程 | `/home/niic/Projects/trans_easy_app` |
| 记录范围 | 自启动迁移、旧腰部配置替换、日志改造、Redis 任务接口排查、Motion busy 缺陷修复 |

### 当前运行状态（记录时）

```text
joint-driver.service       disabled（不再随 systemd 开机自启）
joint-driver.service       active
MainPID                    1341716
启动时间                   2026-10-23 16:56:43
当前二进制                 build-ec/examples/joint_driver_redis（新 spdlog 版本）
工程日志                   /home/niic/Projects/JointDriver/logs/log_2026-10-23.log（已开始写入）

transeasy-manager.service  active
MainPID                    659083
启动时间                   2026-10-23 16:04:55
16:14 左右尝试 restart     超时，服务未重启，运行时缓存可能仍旧
```

当前 `body_flex` 状态：

```json
{
  "enable": 1,
  "joint": [44.425, -90.481, 46.052],
  "moving": false,
  "pose": {"x": 0.000011, "z": 0.499984, "theta": 0.00316}
}
```

机器人实际停在 `z≈0.5 m`，没有运动。

---

## 1. 今日需求变更与实现

### 1.1 取消 joint-driver 的 systemd 开机自启，改由 TransEasy 管理

#### 需求

不再让 `joint-driver.service` 自己随 `multi-user.target` 开机启动，改由 TransEasy 的服务管理列表统一启动/停止。

#### 实现

- 执行 `systemctl disable joint-driver.service`，删除开机启用链接；
- 保留 `/etc/systemd/system/joint-driver.service` 单元本身，仍可由 `systemctl start` 启动；
- 在 TransEasy 的 `config/services/services.yaml` 增加：

```yaml
  joint_driver:
    name: "关节驱动服务"
    unit_name: joint-driver.service
    workdir: "${HOME}/Projects/JointDriver"
    observability:
      log_hint: "日志目录: ${HOME}/Projects/JointDriver/logs；journalctl -u joint-driver.service -f"
```

- 在 TransEasy 的 `systemd/` 源目录增加 `joint-driver.service`，保证重新部署时能安装该单元；
- `ServiceManager.start_all()` 在 TransEasy 启动时调用 `systemctl start joint-driver.service`。

#### 预期启动链路

```text
systemd
 └─ transeasy-manager.service（enabled）
     └─ _autostart_watchdog_services()
         └─ ServiceManager.start_all()
             └─ systemctl start joint-driver.service
                 └─ joint-driver.service 自身 After/Wants=ethercat.service
```

#### 当前状态

- `joint-driver.service`：`disabled` + `active`；
- 16:05 的 TransEasy 日志已出现：

```text
watchdog autostart: joint_driver (关节驱动服务) -> running, 服务已在运行，忽略重复启动。
```

- 待验证：下一次重启后，确认 `joint-driver` 不再由 systemd 直接启动，而是由 TransEasy 拉起。

### 1.2 用 joint_driver 替换旧腰部配置

旧腰部使用的是 `watchdog-waist-control.service` + `HCR-SDK-2`，现已从 TransEasy 服务配置中移除。

清理内容：

- 删除 `trans_easy_app/systemd/watchdog-waist-control.service`；
  - 备份：`/tmp/watchdog-waist-control.service.removed-20261023`
- `config/services/module_upgrades.yaml`：

```yaml
  joint_driver:
    name: "关节驱动服务"
    name_keyword: "JointDriver"
    install_path: "../JointDriver"
    unit_name: joint-driver.service
    service_id: joint_driver
    stop_before_upgrade: true
```

- `config/logs/file_bundles.yaml` 删除旧 `waist_control` 条目，新增：

```yaml
  joint_driver:
    name: 关节驱动服务
    root_dir: "${HOME}/Projects/JointDriver/logs"
    categories:
      - id: runtime
        label: 运行日志
        glob: "log_*"
```

- `install-systemd-units.sh` 的启动示例改为 `joint-driver.service`；
- `watchdog-stacking-debug.service` 的 `Description` 从误写的 `waist_control` 改为 `stacking_debug`；
- 相关文档中的旧腰部服务引用同步替换。

未删除：

- `/home/niic/Projects/HCR-SDK-2` 源码目录保留，未被 TransEasy 启动或升级管理。

遗留：

- TransEasy 的 PyInstaller 打包产物 `backend/dist/backend_server/_internal/config/services/services.yaml` 仍含旧 `waist_control`。需要重新打包后更新，否则运行打包版后端仍会看到旧配置。

### 1.3 日志改造：spdlog + 工程目录

#### 需求

参考 `/home/niic/Projects/HCR-SDK-2/include/common/logger.h` 的 spdlog 方式，把日志写到工程路径下，不再写 `/var/tmp/AGILogs`。

#### 实现

- `include/utils/logger.h` 改为 spdlog 同步 logger；
- 控制台 + `daily_file_sink_mt` 文件输出；
- 日志路径：`<工程根>/logs/log_YYYY-MM-DD.log`；
- 文件保留最近 14 天；
- `-d/--debug` 时终端和文件都输出 DEBUG；
- `examples/redis_bridge/main.cpp`：

```cpp
joint_driver::Logger::setup((exe_dir / "logs").string(), debug_mode);
```

- `CMakeLists.txt` 增加：

```cmake
find_package(spdlog REQUIRED)
target_link_libraries(joint_driver ... spdlog::spdlog)
```

- `.gitignore` 增加 `logs/`；
- `readme.md` 增加日志路径和依赖说明。

#### 当前状态

16:56:43 重启后的新进程已使用新日志：

```text
[2026-10-23 16:56:43.625] [info] Logger initialized: dir=/home/niic/Projects/JointDriver/logs
[2026-10-23 16:56:43.625] [info] [main.cpp:42] JointDriver Redis Bridge starting ...
```

工程日志文件：

```text
/home/niic/Projects/JointDriver/logs/log_2026-10-23.log
```

旧的 `/var/tmp/AGILogs` 历史日志保留，新进程不再写该目录。

### 1.4 修复 Motion busy 状态泄漏

#### 问题

`moveJ` 在进入 `MOVEL` 后，如果关节限位检查失败或轨迹为空，直接 `return`，没有把 `motion_state_` 复位为 `IDLE`。

结果：

- 一次 `z=0.3` 的超限失败后，状态永久停在 `MOVEL`；
- 后续所有 `moveJ` 都返回 `ERR_MOTION_BUSY`；
- `STOP` 只清轨迹队列，没有复位状态，也无法恢复。

#### 修复

`src/robot.cpp`：

- `moveJ` 增加 `failMotion`，在限位失败、空轨迹等早退路径恢复 `IDLE`；
- 队列写入超时时设置 `clear_requested_`，由消费者清队列并复位；
- `writeToCommand()` 处理 `clear_requested_` 时：
  - 清空轨迹队列；
  - 清 `move_filling_done_` / `last_target_valid_`；
  - 如果状态是 `MOVEJ` / `MOVEL`，复位为 `IDLE`。

关键位置：

- [src/robot.cpp](../src/robot.cpp#L60-L72) `failMotion`
- [src/robot.cpp](../src/robot.cpp#L98-L109) 限位/空轨迹早退
- [src/robot.cpp](../src/robot.cpp#L120-L133) 队列超时
- [src/robot.cpp](../src/robot.cpp#L341-L356) clear 请求复位

#### 验证

用 `build-sim` 库做本地单元测试：

```text
invalid move ret=... state=IDLE
valid move ret=0 state=MOVEJ
after clear state=IDLE
PASS
```

- 超限目标失败后状态回到 `IDLE`；
- 正常目标仍能进入 `MOVEJ`；
- 清理轨迹后状态回到 `IDLE`。

`build-ec` 和 `build-sim` 均已重新编译。16:56:43 的重启进程已经加载新代码。

---

## 2. 缺陷与风险记录

### D-001 `waist_move` 没有订阅者，任务不生效

**现象**

通过 Redis 的 `waist_move` 下发任务，腰部无反应。

**根因**

JointDriver 只订阅：

```text
<robot.name>_control
```

当前配置中的机器人名是 `body_flex` / `body_twist`，实际控制键是：

```text
body_flex_control
body_twist_control
```

`waist_move` 是旧 HCR-SDK-2 的键名，当前进程没有订阅它。

**证据**

```text
PUBSUB CHANNELS __keyspace@0__:*
__keyspace@0__:body_twist_control
__keyspace@0__:body_flex_control

NUMSUB __keyspace@0__:waist_move -> 0
NUMSUB __keyspace@0__:body_flex_control -> 1
```

**处理**

- 当前上层发送端应改用 `body_flex_control`；
- 如果必须兼容旧接口，需要在 `RedisBridge` 中增加 `waist_move` → `body_flex` 的映射；
- README 中的 Redis 接口仍是旧键名，待更新。

**状态**

已定位，代码未改；属于上层接口/文档迁移项。

---

### D-002 Motion busy 状态泄漏

**现象**

一次超限目标失败后，后续任务持续 `Motion busy (MOVEL)`，但 `body_flex_state.moving=false`。

**根因**

`moveJ` 在进入 `MOVEL` 后，限位/空轨迹早退没有恢复 `IDLE`；`STOP` 也不复位状态。

**处理**

已修复，见 1.4；单元测试通过，16:56 新进程已加载。

**状态**

已修复并部署。

---

### D-003 sim 与生产共用 Redis 键，误触发真机动作

**现象**

2026-10-23 15:32 做 sim 启动验证时，sim 进程启动会向 `body_flex_control` 写入零位命令。该 `SET` 被正在运行的 `joint-driver.service` 捕获，生产 EtherCAT 服务执行了：

```text
body_flex: MoveJ [2.32, -3.80, 1.89]° -> [0, 0, 0]°
```

约 3 秒后完成，机器人产生了未经授权的小幅归零动作。

**根因**

- `RedisWrapper` 固定连接 `127.0.0.1:6379`；
- sim 与生产使用同一组 `<robot>_control` 键；
- `startSubscription()` 启动时会主动写零位命令。

**风险**

高。任何 sim/测试进程都可能控制生产机器人。

**建议**

- sim 使用独立 Redis DB、端口或 key 前缀；
- 在生产服务运行时禁止启动 sim 示例；
- 增加启动前检查：检测到生产服务 active 时拒绝 sim 启动；
- 移除或显式开关 `startSubscription()` 的初始零位命令。

**状态**

未修复，待处理。

---

### D-004 TransEasy restart 超时

**现象**

尝试 `systemctl restart transeasy-manager.service` 时返回：

```text
Failed to restart transeasy-manager.service: Connection timed out
```

服务仍以原 PID `659083` 运行，未真正重启。

**影响**

- `module_upgrades.yaml`、`file_bundles.yaml` 的运行时缓存可能仍是旧内容；
- 日志导出页可能暂时看不到 joint_driver；
- 需要等下一次成功重启或重启机器后才能确认。

**处理**

未强制 kill，避免影响 API/WebRTC。建议在现场方便时重启，或重启机器验证。

**状态**

未解决。

---

### D-005 `action 22/24` 不是真正的笛卡尔直线

**现象**

`action 22` 名为 `MOVE_L_ABS`，但 `handleMoveL()` 最终调用 `mgr_->moveJ(...)`；`Robot::moveL()` 整段被注释，直接返回成功。

**影响**

- 22/24 实际是 IK 后关节空间运动；
- 不是笛卡尔直线插补；
- 上层若依赖直线轨迹，需要重新评估。

**状态**

已知限制，未修改。

---

### D-006 `processCommand` 中忙/未就绪检查条件恒为假

**位置**

`examples/redis_bridge/redis_bridge.cpp:149-168`：

```cpp
if (robot->cmd.action == ActionType::MOVE_J_ABS &&
    robot->cmd.action == ActionType::MOVE_L_ABS &&
    robot->cmd.action == ActionType::SPEED_L &&
    ...)
```

一个 `action` 不可能同时等于多个值，条件永远为 false。

**影响**

- “另一个任务正在运行”检查未执行；
- “机器人未就绪”检查未执行；
- 并发/过早任务可能进入下层，由 Robot 层再次拒绝。

**状态**

未修复，建议改成 `||` 或 `switch`。

---

### D-007 README 的 Redis 接口与实现不一致

**不一致点**

- README 使用 `waist_move` / `waist_move_ans` / `head_status`；
- 实现使用 `<robot.name>_control` / `_result` / `_state`；
- 当前机器人名是 `body_flex` / `body_twist`，不是 `waist` / `head`；
- `armID` 只校验范围，不参与机器人选择，真正路由靠 key 前缀。

**状态**

README 的日志和依赖部分已更新；Redis 接口章节仍待更新。

---

### D-008 启动自动上使能与零位命令风险

**行为**

- `joint-driver` 启动后，Redis bridge 首轮循环会对所有机器人 `setPower(name, true)`；
- `startSubscription()` 会写初始零位命令；
- `Restart=always` 会让服务异常退出后自动重启并再次执行这些动作。

**风险**

重启/崩溃恢复可能自动上使能并产生运动，尤其与 D-003 叠加时。

**状态**

未修改。建议将自动上使能、初始零位命令改为配置开关或显式命令。

---

### D-009 `z=0.3 / 0.35` 在当前限位下不可达

`body_flex` 当前限位：

```yaml
min_joints: [-10, -100, -50]
max_joints: [50, 5, 90]
```

`z=0.3` 时逆解得到关节 0/1：

```text
Target[0] = 63.28°  (limit [-10, 50])
Target[1] = -130.03° (limit [-100, 5])
```

`z=0.5` 时关节 1 已到 `-90.48°`，接近下限 `-100°`。因此不要继续向下压；测试建议从 `z=0.5` 向上，例如 `z=0.6`、`z=0.7`。

**状态**

配置/机械限位约束，不是代码缺陷。

---

### D-010 PyInstaller 打包产物仍含旧腰部配置

**位置**

```text
/home/niic/Projects/trans_easy_app/backend/dist/backend_server/_internal/config/services/services.yaml
```

仍包含 `waist_control` / `watchdog-waist-control.service`。

**影响**

运行 PyInstaller 打包版后端时，仍可能显示旧腰部模块。

**处理**

重新打 TransEasy 包，或在部署脚本中同步 `config/`。

**状态**

未处理。

---

## 3. 验证记录

### 3.1 编译

```text
build-ec   OK
build-sim  OK
```

新二进制均链接 spdlog：

```text
libspdlog.so.1 => /lib/aarch64-linux-gnu/libspdlog.so.1
```

### 3.2 配置加载

TransEasy 三个配置均能正常解析：

```text
services joint_driver: joint-driver.service
upgrade joint_driver: /home/niic/Projects/JointDriver
log root: /home/niic/Projects/JointDriver/logs
allowed: True
bundles: joint_driver, arm_control, strategy, slam, slam_bridge, camera_driver, perception
```

旧腰部引用检查：

```text
watchdog-waist-control / waist_control / HCR-SDK-2
-> 源码配置（services / module_upgrades / file_bundles / systemd）中已无引用
-> PyInstaller 打包产物 backend/dist 仍含旧配置，见 D-010
```

### 3.3 日志

新进程已写出：

```text
/home/niic/Projects/JointDriver/logs/log_2026-10-23.log
```

首行：

```text
[2026-10-23 16:56:43.625] [info] [:] Logger initialized: dir=/home/niic/Projects/JointDriver/logs, debug=false
```

### 3.4 Motion busy 修复

单元测试结果：

```text
invalid move ret=... state=IDLE
valid move ret=0 state=MOVEJ
after clear state=IDLE
PASS
```

---

## 4. 待办事项

1. **验证开机自启动链路**：重启后确认 `joint-driver.service` 不再由 `multi-user.target` 直接启动，而由 TransEasy 的 `start_all()` 启动。
2. **重启 TransEasy**：让 `module_upgrades.yaml` / `file_bundles.yaml` 的运行时缓存刷新；当前 `systemctl restart` 超时，需另找时间或重启机器。
3. **更新 README 的 Redis 接口章节**：`waist_move` → `body_flex_control`，删除旧 `head_status` 等描述，明确 `armID` 不参与路由。
4. **修复 `processCommand` 条件**：`&&` → `||` 或 `switch`，补上忙/未就绪检查。
5. **隔离 sim 与生产 Redis**：独立 DB/端口/前缀，避免 D-003 再次发生。
6. **评估 `action 22/24` 语义**：实现真正 MoveL，或在文档中明确“IK + 关节空间运动”。
7. **现场验证 Motion busy 修复**：先发一个超限目标（返回 -1），再发可达目标（例如 z=0.6），确认不再出现永久 busy；执行前确认现场安全。
8. **重新打包 TransEasy**：清除 `backend/dist` 中的旧 waist 配置。
9. **清理旧日志**：确认新工程日志正常后，再归档/清理 `/var/tmp/AGILogs`。

---

## 5. 变更文件清单

### JointDriver

| 文件 | 变更 |
|---|---|
| `include/utils/logger.h` | 自定义异步 logger → spdlog 同步 logger |
| `CMakeLists.txt` | 增加 `find_package(spdlog)` 和 `spdlog::spdlog` 链接 |
| `examples/redis_bridge/main.cpp` | 日志目录改为 `<工程根>/logs` |
| `src/robot.cpp` | Motion busy 状态泄漏修复；clear 请求复位状态 |
| `readme.md` | 增加 spdlog 依赖和工程日志说明 |
| `.gitignore` | 增加 `logs/` |
| `doc/2026-10-23-changes-and-defects.md` | 本记录 |

### TransEasy

| 文件 | 变更 |
|---|---|
| `config/services/services.yaml` | 增加 `joint_driver` 服务 |
| `config/services/module_upgrades.yaml` | `waist_control` → `joint_driver` |
| `config/logs/file_bundles.yaml` | 删除旧 waist 日志条目，增加 joint_driver |
| `systemd/joint-driver.service` | 新增可部署单元 |
| `systemd/watchdog-waist-control.service` | 已删除，备份在 `/tmp` |
| `systemd/watchdog-stacking-debug.service` | 修正错误 Description |
| `install-systemd-units.sh` | 启动示例改为 joint-driver |
| `docs/engineering-architecture.md` | 服务列表更新 |
| `docs/module-upgrade.md` | 升级模块表更新 |

### 系统

| 项 | 变更 |
|---|---|
| `/etc/systemd/system/joint-driver.service` | 保留，`systemctl disable`（不再开机自启） |
| `/var/tmp/AGILogs` | 旧日志保留，新进程不再写入 |

---

## 6. 回滚方式

### 恢复 joint-driver 开机自启

```bash
sudo systemctl enable joint-driver.service
```

并从 `trans_easy_app/config/services/services.yaml` 删除 `joint_driver` 段，重启 TransEasy。

### 恢复旧腰部 unit（仅文件）

旧 unit 备份：

```text
/tmp/watchdog-waist-control.service.removed-20261023
```

但旧 `HCR-SDK-2` 服务已不再由 TransEasy 管理；是否恢复需单独确认。

### 恢复旧日志路径

将 `examples/redis_bridge/main.cpp` 中：

```cpp
joint_driver::Logger::setup((exe_dir / "logs").string(), debug_mode);
```

改回旧路径并重新编译；旧日志仍保留在 `/var/tmp/AGILogs`。
