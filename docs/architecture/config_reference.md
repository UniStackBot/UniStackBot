# 宿主线程配置参考

将现场 CPU 分配写进部署 overlay 的 `runtime.threading`。在独立的 `unistackbot.runtime/1` 预设中直接写顶层 `threading`。模型清单的 `controllers` 只描述资源与拓扑，插件私有参数无需知道工控机核号。

## R1 Pro 分域示例

以下示例假设 CPU 0、6、7、8、9 可用，CM 实际运行在 CPU 0，四条真机总线使用 CPU 2–5。保存为 `/tmp/site.yaml`，先用 mock 核对线程名和调度结果。实时策略需要目标机相应的调度权限。

```yaml
runtime:
  flight_recorder:
    enabled: true
  threading:
    cm:
      policy: fifo
      priority: 50
      cpu: 0
    worker_default:
      policy: other
      priority: 0
      cpus: [8, 9]
    flight_recorder:
      nice: 10
    by_controller:
      left_arm_controller:
        execution_mode: async_worker
        policy: rr
        priority: 40
        cpu: 6
      right_arm_controller:
        execution_mode: async_worker
        policy: rr
        priority: 40
        cpu: 7
      chassis_controller:
        execution_mode: inline_rt
```

```bash
ros2 launch unistackbot_bringup robot.launch.py robot:=r1_pro mode:=split backend:=mock overlay:=/tmp/site.yaml
```

| 配置块 | 作用 |
|---|---|
| `cm` | Mock 和 Real 由 `unistackbot_control_node` 在 `cm_rt` 线程应用调度配置。缺省尝试 FIFO 50，权限不足降级到 OTHER。配置了 `cm` 但未绑核时避开真机总线核。MuJoCo 和 Gazebo 仍由各自的仿真宿主托管。 |
| `worker_default` | 全部独立算法线程的默认配置。缺省使用 OTHER、优先级 0、nice 0、自动避核。 |
| `flight_recorder` | 后台落盘线程的独立配置。OTHER 默认 nice 10。录制开关、容量和目录仍在 `runtime.flight_recorder`。 |
| `by_controller.<实例名>` | 按实例覆盖 worker 默认值。显式单核或核池整体替代继承的核选择，其余字段逐项覆盖。 |

## 字段与优先级

| 字段 | 允许值与约束 |
|---|---|
| `execution_mode` | 仅实例项允许。CLI 优先于实例项，实例项优先于原有 `runtime.execution_mode`。默认 `async_worker`。 |
| `policy` | `other`、`fifo` 或 `rr`，默认 `other`。 |
| `priority` | 整数。OTHER 必须为 0，FIFO 和 RR 要求 1–99。 |
| `nice` | 整数。OTHER 为 −20 至 19，实时策略为 0。 |
| `cpu` | 单个整数。−1 表示自动选择，非负值显式指定一个逻辑 CPU。 |
| `cpus` | 非负整数列表，元素唯一，与 `cpu` 二选一。空列表表示自动选择。Linux 固定长度 CPU 集支持索引 0–1023，实际可用核由部署环境决定。 |

1. 未知字段和未知实例拒绝启动。`inline_rt` 共用 CM 线程，不接受实例级 worker 调度字段。CLI 强制 `inline_rt` 时忽略 worker 分配并检查实例项结构，仍执行已有的内联总预算检查。
2. 真机后端按启用泵线程的总线的 `scheduling.cpu_affinity` 预留核，省略时取 2，−1 不预留。CM 声明的核不能与任何总线重合。模拟后端不预留真机总线核。
3. worker 和落盘线程显式选核不能触及保留核。编译器将非空保留核并集排序，生成 `worker.excluded_cpus` 和已启用录制的 `flight_recorder.thread.excluded_cpus`。部署配置无需手填这些内部字段。
4. 当前模式同时活跃的实时 worker 不能显式独占同一核。单元素核池也按单核检查。切换控制组合前应复核目标模式，普通线程可共享核池。
5. 实时 worker 优先级必须低于已声明的实时 CM 和每条真机线程式总线的优先级。总线优先级缺省取 85。

仅 `cm.lock_memory` 可请求锁定进程内存（默认关闭）；权限不足时告警并继续。

## 运行期核对

线程入口先显式设为 SCHED_OTHER，再应用核选择与请求的策略。自动选择从线程当前允许核集剔除保留核。剔除后没有可用核时会告警并以普通策略继续，原亲和性可能仍包含保留核。不要用单核 taskset 启动含后台线程的进程。实时权限不足时会告警并再次显式降级。降级后应检查异步输出超时和调度长尾，不能据此假设已达到实时目标。

查找启动日志中的 `rt_tune`、TID、策略、优先级和 CPU 列表。Mock 和 Real 的控制循环线程名为 `cm_rt`。算法线程名为 `w_<实例名>`，Linux 仅保留前 15 字节。落盘线程名为 `flight_dump`。可用 `ps -L -p <PID> -o tid,comm,cls,rtprio,ni,psr` 查看线程，用 `taskset -pc <TID>` 核对实际允许核集。

参见[控制器配置指南](../guides/controller_config_guide.md)与[时间和实时性契约](timing_and_time_contract.md)。

## 异步唤醒与总线直驱

`runtime.async_worker_wakeup` 可设置 `polling` 或 `event`，默认 `polling`。`runtime.threading.by_controller.<controller>.async_worker_wakeup` 可覆盖该实例的设置。内联控制器显式配置任何异步唤醒值都会被拒绝。

`unistackbot.hardware/2` 的 `buses.<bus>` 支持以下字段。

| 字段 | 含义 |
| --- | --- |
| `execution_mode` | `threaded` 为默认值；`external_driven` 用于 UDP 与 CAN-FD。 |
| `max_rx_frames_per_cycle` | 可选正整数，限制每拍处理的接收帧。省略时使用主站默认上限。 |
| `io_budget_us` | 可选正整数，仅用于直驱。单条总线不超过 CM 周期。 |
| `timing_mode` | 直驱仅接受 `detached`（默认）。 |

把继承了调度的总线切换到直驱时，可在 overlay 用 `scheduling: null` 清除继承的线程配置。直驱总线不保留总线核，也不对 worker 施加总线线程优先级约束。配置编译将活跃直驱总线预算加上活跃 `inline_rt` 控制器预算，拒绝超过 CM 周期 50% 的配置。未指定直驱 I/O 预算的总线在编译时按 100 µs 折算；只有显式配置 `io_budget_us` 才启用运行时超期计数。运行时统计见 [时间与时序契约](timing_and_time_contract.md)。
