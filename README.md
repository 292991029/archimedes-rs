# archimedes-rs · Rust + Rapier2D `f64`

独立的 CPU 物理原型，使用 `rapier2d-f64`、`enhanced-determinism` 和 Rayon。读入 P1 或 P1.5 的机械 JSON，按 plain.1 世界规则做单频通断电配对。可作为 Rust 库使用，也可从命令行批量评价。运行无需调用 Python。P2 正式实验仍使用原来的 Python/Pymunk 路径，两种求解器分别记录结果。

## 轻量回归

在仓库根目录运行。依赖已缓存时可加 `--frozen` 离线构建。自检使用仓库内的 `fixtures/p15/roll.json`，请保留原相对目录。

```powershell
# 单元测试包括下方 verify 的六项物理检查
cargo test --release

# 只想查看六项自检的数值时运行
cargo run --release -- verify

# 单台运行，输出 JSON
cargo run --release -- run fixtures\p15\roll.json --hz 480

# 对不同机械并行评价，结果写入 Rust 构建目录
cargo run --release -- batch fixtures\p15 --threads 2 > target\pairs.jsonl

# 可选回放，按需记录一台
cargo run --release -- run fixtures\p15\roll.json --record > target\roll-replay.json

# 用同一频率逐个评估目录内的 JSON
cargo run --release -- compare fixtures\p15 --hz 480

# 小规模重复运行，观察当前机器上的吞吐和一致性
cargo run --release -- bench fixtures\p15\roll.json --runs 4 --hz 480
```

## 批量评价

`batch <目录>` 按文件名排序读取该层的 JSON。`batch -` 从标准输入读取 UTF-8 JSON Lines，每行一台完整机械，空行也会得到一条错误记录；单行上限为 4 MiB，超长行会报错并继续处理后续请求。普通的多行 JSON 文件请用目录模式或先转成单行。每 32 个请求为一块，按输入顺序输出并刷新，最后不足一块时读到 EOF 再输出。管道上游发完请求后须关闭输入。默认按块复用，键包含校验后的全部结构和控制器；传入 `--cache N` 可启用最多 N 条的跨块复用缓存（FIFO 淘汰）。

每条标准输出都含从 0 开始的 `index`、文件名 `file`、首次请求编号 `reused_from`、输入错误 `error` 和配对结果 `result`。首次计算的 `reused_from` 为空。复用项也带完整结果，汇总物理开销时仅计首次计算。输入不合法时 `result` 为空，物理试验失败时看 `result.reason`。其余行继续执行。退出码取本批最高值。

批量输出省去所有耗时字段，便于在同一机器和同一构建下按字节比较。标准错误单列请求数、输入错误、复用数、实际评价数、有效与失败配对数、求解开销、线程数和墙钟时间；传入 `--stats-json` 可改为单行 JSON 汇总。`valid_per_s` 用实际有效配对数除以整批时间，包含输入等待和输出时间。`batch`、`certify` 和 `bench` 可用 `--threads N` 限制 Rayon 线程数。

## 三档复核与稳健性

```powershell
# 三档频率（480/960/1920 Hz）复核，并执行 480 Hz first/second/tape 诊断对照
cargo run --release -- certify fixtures\p15\roll.json --diagnostics

# 额外执行六种单因素扰动（960 Hz），带传感器样机同步重放标准 960 Hz 指令带
cargo run --release -- certify fixtures\p15\roll.json --robust --diagnostics --threads 4
```

`certify` 会并行调度三档与六扰动，并在内部通过 `OffCache` 安全复用同结构同传感器质量的断电基线（`off`）。若 `verdict.status == "confirmed"`（且在 `--robust` 下 `verdict.robust == true`），退出码为 0，否则为 1。

库入口见 [src/lib.rs](src/lib.rs)。用 `Machine::from_json` 或 `Machine::from_file` 校验后，调用 `Evaluation::new(480)?` 创建设置。`evaluate(&machine)` 评价单台，`evaluate_batch(&machines)` 按复杂度降序（LPT）并行调度并按原顺序返回。纯控制参数搜索可传入线程安全的 `OffCache` 调用 `evaluate_cached` / `evaluate_batch_cached` 复用断电基线；`evaluate_with_mode` 支持 `ControlMode::On`、`First`、`Second` 和 `Tape(&[u64])`；`certify` 执行完整三档/扰动/诊断流程。默认关闭 `record` 和 `timings`。

## 场景与回放

`run` 和 `batch` 可选 `--scene`，一次只改一个因素。默认 `plain`。下表与 P1.5 的单因素扰动一致。倾转后重新计算最低点并让货箱中心从 x = 0 开始。货重变化会重新计算刚体质心和惯量。

| 参数 | 相对默认值的变化 |
|---|---|
| `tilt-`、`tilt+` | 装配初始姿态 −2°、+2° |
| `grip-`、`grip+` | 地面摩擦系数 0.9、1.1 |
| `light`、`heavy` | 货箱质量 0.9、1.1 kg |

加 `--record` 后，配对结果中包含刚体局部坐标下的 `geometry`。每次完整试验有 441 个 `frames`（从 0 到 22 秒，20 Hz，含首尾）和工作期的 400 条 `tape` 控制选择位掩码。失败时仅保留已采到的数据。每帧按 P2 列顺序存放时间、货箱位移、质心位移、剩余焦耳、最近 50 ms 的接地刚体掩码、控制选择掩码、各刚体的 x、y 和连续角度（弧度），最后一列为货箱最近 50 ms 是否触地。位置用米。可以直接用这些数据重绘运动。当前不读取控制带进行重新求解，也不直接写 P2 数据库。

## 怎样读结果

- `--hz` 默认 480，可选 480、960、1920。每条命令只测一个频率。有效距离允许为零或负数，`distance: null` 表示无成绩，原因见 `reason`。单频结果不能直接确认三档精度或环境稳健性。
- `wait_s` 记录落稳阶段实际完成的模拟时长，`steps` 为已执行积分的步数，含积分后才被保护条件拦下的一步。每步默认 8 次求解，仅异常增能会重建整对试验，依次改用 16、32 次。`energy_retries` 分列断电和通电步数。`total_steps` 汇总整对及重试，`solver_work` 按每次实际步数乘对应求解迭代数后相加。该数值只用于同一求解器内比较。
- `failure` 记录判定阶段、时间、电量和控制选择。落稳阶段从装配开始计时，此后从落稳完成开始计时。穿透给出两个形状，轴速和锚点异常给出原始关节号，行程异常给出焊接后的刚体号。编号均从 0 开始。触发保护的部件不一定是根因。
- 完整试验的 `seconds` 为 22 个逐秒进展中位数。`gains` 为工作期每 5 秒刷新历史最佳进展的增量。`multi` 要求至少两段增量达到 0.1 m 且至少一段在后半程。`flight` 为整机腾空比例，`swing` 为货箱高度 P95−P5，`cell` 是 P2 行为格，阈值相等时归低档。`gravity` 仅提示势能下降曾超过 1 J 且超过当时已耗电量。`changes` 按马达顺序给出换档次数。
- 原有货箱触地、倒置、倾角、冲击指标仍统计前 20 秒，`box_turns` 是该期净转圈数，`box_peak_ns` 是货箱与地面单步竖直法向冲量峰值（N·s）。`delivery` 另计触地、倒置、倾角和冲击到第 22 秒，`observed_s` 给出实际观测长度。上述观测不改变运距评分。
- 起点核对涵盖步号、位置、旋转、线速度、角速度、接地历史和电量。电池扣款与正轴功、发热、传感器耗电之和的绝对差为 `balance_error_j`。超过 1e-8 J 或断电耗电时不计成绩。
- `bench` 默认重复 64 次，逐次比较整份非计时配对结果。只有取得成绩的完整配对计入 `throughput`。只跑一次或有失败时，`deterministic` 显示 `unverified`。性能比较请固定样机、频率、线程数、编译配置和运行次数。短测不适合推算整夜产量。
- 退出码 0 表示请求成功，1 表示自检失败、配对无成绩或重复运行不一致，2 表示参数或输入有误。`compare` 会继续处理剩余文件并汇总退出码。

## 计算和校验

1. 两种文件格式共用材料、索引、关节、几何、焊接与闭环检查。P1 采用恒定控制，P1.5 严格匹配五种控制器的字段。形状密度为 0，直接将解析质量和按平行轴定理计算的惯量赋给复合刚体，关闭休眠。地面与零件摩擦系数分别为 1.0 和 0.8，按乘积合并，恢复系数为 0。
2. Rapier 会提前创建预测约束。接地信号要求活动接触点的间隙 ≤ 1e-8 m，或本步法向冲量 > 1e-10 N·s。控制器看整个指定刚体过去 50 ms 的接地历史，货箱触地只看箱体自身。交付观察使用当步的实际接地事件。
3. 转速反馈使用两次相对旋转之间的最短有符号角差。在 32 rad/s 轴速保护与 20 Hz 控制下，单次采样最大转角为 1.6 rad，小于 π。按上一段有方向的目标判断，连续三次低速才换档。
4. Rapier TGS 先更新速度再推进位置。常规子步长度为 `h = dt / num_solver_iterations`，自由飞行时每个刚体的能量修正为 `−m g h vy / 2`。该修正用于增能审计，不参与电池扣款。发生 CCD 进一步切分时使用名义子步，碰撞及约束也可能引入离散误差。
5. 常规试跑保留行程比保护。高速碰撞自检在诊断模式下额外为一根杆开启动态 CCD，检测它与另一根普通动态杆的碰撞。货箱最大倾角和约 20 ms 滑窗冲击值仅作观察。

进展中位数复用一秒的样本缓冲区。计分仍只取 (19, 20] 与 (21, 22] 两个中位数的较小值，再扣正向断电漂移。工作期高度分位数在原数组中选取。逐步检查状态、关节分离、穿透、轴速、行程、增能和断电漂移。马达复用装配时分配的电池槽位，通断电两次计算各自重建物理世界。
