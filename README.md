# robot_resource_governor

独立的嵌入式机器人资源治理子系统（零 ROS 依赖 C++20 核心库 + 独立 CLI 守护进程 + 可选 ROS 2 诊断节点），设计上可直接整体拆分为独立仓库。

## 核心能力

1. **Linux 异构/同构 CPU 拓扑自动发现 (`cpu_topology`)**：自动读取 sysfs `cpu_capacity` / `cpuinfo_max_freq`，识别 RK3399（4×A53 + 2×A72）、RK3588（4×A55 + 4×A76）或 RPi4/x86 同构核，按角色（`rt` / `nav` / `bg`）分配核心，消除硬编码核号。
2. **cgroup v2 角色池与无权限降级 (`cgroup_controller`)**：统一配置 `cpuset.cpus`、`cpu.weight`、`cpu.max`、`memory.high`；无 cgroup 写权限时自动回退至 `sched_setaffinity` + `setpriority`，零崩溃、零死锁。
3. **低频迟滞温控与过载降载 (`policy_engine`)**：`NORMAL ⇄ THERMAL_THROTTLE ⇄ OVERLOAD_SHEDDING` 状态机配合进入/退出双迟滞保持窗口（默认 5s / 10s），防瞬时尖峰震荡；同时内置单线程死循环（`RUNAWAY_THREAD_CPU`）与进程内存泄漏（`RSS_LIMIT_EXCEEDED`）看门狗。
4. **低扰动线程治理 (`governor`)**：仅对新发现或角色变更的线程执行一次绑核，绝不每周期反复迁核打穿 L1/L2 缓存。

## 独立构建（零 ROS 依赖）

```bash
cmake -S src/robot_resource_governor -B build_rrg \
  -DRRG_BUILD_ROS=OFF -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build_rrg -j"$(nproc)"
ctest --test-dir build_rrg --output-on-failure

# 单次演练（只读 dry-run）
./build_rrg/robot_resource_governor_daemon --dry-run --once
```

## ROS 2 构建与运行

```bash
colcon build --packages-select robot_resource_governor --cmake-args -DCMAKE_BUILD_TYPE=Release
ros2 run robot_resource_governor robot_resource_governor_node \
  --ros-args --params-file src/robot_resource_governor/config/governor.yaml
```
