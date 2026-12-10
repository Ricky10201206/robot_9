## Joint Driver

## 编译

依赖：Eigen3、yaml-cpp、fmt、spdlog、nlohmann_json、hiredis；EC 后端还需要 `third_party/EC` 下的 ethercat-cpp 及 Necro SDK。

统一使用固定入口：

```shell
./build_BodyControl.sh        # 自动：x86 默认 sim，ARM/aarch64 默认 ec
./build_BodyControl.sh ec     # EtherCAT 真机（需要 Necro/ethercat-cpp）
./build_BodyControl.sh sim    # 仿真
```

产物统一在 `build/`，Redis 程序为：

```text
build/test_redis
```

启动指令与 HCR 一致：

```bash
cd build
./test_redis
```

sim 版本默认读取 `config/config-sim.yaml`；ec 版本默认读取 `config/config.yaml`。也可以显式指定：

```bash
./test_redis -c ../config/config-sim.yaml
```

`ec` 和 `sim` 的 `COMM_BACKEND`、编译宏不同，不能安全共用一个未重新 configure 的构建目录；脚本每次删除 `build/` 后重新配置，保证干净。旧的 `build-ec/`、`build-sim/` 是之前手工执行的两种配置产物，不再需要；确认新产物和 systemd 路径切到 `build/` 后可以删除。

如果 systemd 的 `ExecStart` 仍指向 `build-ec/examples/joint_driver_redis`，需要改为 `build/test_redis`，否则编译的是 `build/`、运行的仍是旧二进制。

## 启动

与 HCR 保持一致，进入 build 目录执行：

```bash
cd build
./test_redis
```

HCR 的 systemd 启动命令是：

```text
WorkingDirectory=/home/hc_sq/data/Projects/HCR-SDK-2/build
ExecStart=/bin/bash -c 'set -e; source /opt/ros/humble/setup.bash; exec ./test_redis'
```

JointDriver 的 EtherCAT 版本不需要 ROS，systemd 可写成：

```ini
[Service]
WorkingDirectory=/path/to/JointDriver/build
ExecStart=/bin/bash -c 'set -e; exec ./test_redis'
```

如果现场也想保留完全相同的 shell 包装，可以保留 `source /opt/ros/humble/setup.bash`，但 JD 的 EtherCAT 后端不依赖它。


## 日志

日志使用 `spdlog` 同步输出，写入工程根目录下的 `logs/`，按天切分：

```text
logs/log_YYYY-MM-DD.log
```

保留最近 14 天。`-d` / `--debug` 会把终端和文件级别都调到 DEBUG。


## 变更记录

- [2026-10-23 修改与缺陷记录](doc/2026-10-23-changes-and-defects.md)


## Redis 接口

本程序使用 HCR-SDK-2 腰部协议，协议 key 与 HCR 腰部节点一致：

- 控制：`waist_base`（连接/使能/清错）、`waist_move`（运动/取消/退出）、`waist_cancel`（取消）
- 应答：`waist_base_ans`、`waist_move_ans`
- 状态：`waist_status`

### 关节控制

```json
{
  "taskID": 1234111,
  "armID": 3,
  "action": 20,
  "params": {
    "joint": [21.7446, 11.0193, 15.4726],
    "speed": 0.5
  }
}
```

`joint` 为 HCR 约定的物理关节角，单位 deg。JD 内部关节 1/2 方向为 `-1`，程序会在协议层自动换算。

### 位置控制

```json
{
  "taskID": 1234111,
  "armID": 3,
  "action": 22,
  "params": {
    "pose": { "x": 0.041508, "z": 0.514687, "theta": 60 },
    "speed": 0.5
  }
}
```

`x/z` 单位 m，`theta` 单位 deg。

### 速度控制

```json
{
  "taskID": 1234111,
  "armID": 3,
  "action": 27,
  "params": { "vx": 0.1, "vz": 0.1, "vtheta": 0.2 }
}
```

每条消息执行一个 10 ms 速度步长，与 HCR `speedl_core` 一致；上层需要连续发送。

### 应答

运动应答写到 `waist_move_ans`：

```json
{
  "taskID": 1234111,
  "armID": 3,
  "action": 20,
  "params": { "return": 0 }
}
```

`return`：`0` 成功，`-1` 失败，`-2` 被取消/抢占。

### 状态

以 100 Hz 写 `waist_status`：

```json
{
  "timestamp": 1769742947932750446,
  "joint": [21.7446, 11.0193, 15.4726],
  "pose": { "x": 0.041508, "z": 0.514687, "theta": 60 }
}
```
