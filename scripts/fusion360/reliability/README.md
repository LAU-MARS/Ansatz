# Fusion 360 Gallery 运动与限位回归

[2026-12-16 三阶段实测](results-2026-12-16.md) 汇总了往返、限位、闭环停步的结果和剩余反例，附有[三维对照复现步骤](../reliability_lab.md)。

这里冻结 2026-12-16 全库评测中的驱动、方向、目标和原始成绩。原始装配、映射、轨迹只保留在本机。[grades.tsv](grades.tsv) 只有样本 ID、卷号、历史分类、多圈测试索引与曾经越限的关节编号。重建不运行候选求解器，不能用新的求解结果替换旧成绩。

## 从 11 卷重建

在仓库根目录执行。数据按 [Fusion 360 Gallery 许可](https://github.com/AutodeskAILab/Fusion360GalleryDataset/blob/master/LICENSE.md) 用于非商业研究。下载和解包需要 7-Zip，详见[下载说明](../README.md)。已有 `local-data/fusion360/volumes/00…10/<样本 ID>/assembly.json` 可跳过下载和解包。初次验证环境为 Python 3.11.14、NumPy 2.4.6。

```sh
python -m pip install numpy
python scripts/fusion360/download_assembly.py --extract-to local-data/fusion360/volumes
python scripts/fusion360/rebuild_reliability.py
cargo build --release --locked -p ansatz-cli
```

重建脚本逐个读取 1,111 个基线装配，检查原始文件集合的 SHA-256。1,101 个用于运动评测，其中 262 个也有可验证的标量限位。其余 10 个初始姿态越限，仅作为拒绝对照。另有 51 个原评测无法映射多轴限位的装配及 1 个转换失败的装配，均未加入这批固定方向。新增圆柱限位评测应另列。

默认输出到 `local-data/fusion360/reliability-baseline`。指定 `--volumes` 可切换解包目录，`--out` 可选择新的空白路径。工具拒绝复用现有目录。校验值包含适配后的映射、驱动目标和分类。若依赖版本或适配器改变导致映射漂移，脚本会报错，保留中间文件供对比。只有成功通过哈希校验才生成清单。

两个评测脚本均支持从上述新目录读取输入。省略 `--audit` 时仍读取原评测的 `local-data/fusion360/full-audit`。两套清单都有独立的固定 SHA-256。重建目录只含回归所需数据，未复刻原评测的耗时、轨迹或审计报告。

## 验收命令

```sh
python scripts/fusion360/bench_reliability.py --audit local-data/fusion360/reliability-baseline --suite cycles
python scripts/fusion360/bench_reliability.py --audit local-data/fusion360/reliability-baseline --suite drift --workers 8
python scripts/fusion360/bench_limit_repair.py --audit local-data/fusion360/reliability-baseline --suite all
python scripts/fusion360/bench_reliability.py --audit local-data/fusion360/reliability-baseline --suite all --workers 8
```

| 脚本 | 套件 | 口径 |
|---|---|---|
| `bench_reliability.py` | `cycles` | 旧默认驱动发生漂移的 15 个装配。每个在一个会话连续往返 20 圈，检查每次归零的峰值 |
| 同上 | `drift` | 477 条短行程与 517 条长行程漂移反例。只有实际完成并通过回程验证才算修复 |
| 同上 | `all` | 6,246 个坐标 × 正负两个方向 × 短长两档，共 24,984 条。每条使用新进程，保留基线成绩和分类变化 |
| `bench_limit_repair.py` | `hits` | 旧版几何修复后越限的 89 件装配，涉及 97 个坐标 |
| 同上 | `bounded` | 上述 89 件加上 173 件从未越限的对照。每件分别验证原始快照和 1 mm 扰动后修复 |
| 同上 | `all` | 上述 262 件加上 10 件原始越限拒绝对照。原始几何正确时不得自动重设越限零位 |

结果默认写入 `local-data/fusion360/reliability/<时间>-<套件>`，也可指定新的 `--out` 路径。检查 `summary.json` 的 CLI 和清单摘要。运动明细写入 `cases.jsonl`，限位明细在汇总文件的 `cases` 中。默认超时为每个 CLI 进程 35 秒，耗时受并行度影响。完整性或输入校验不通过会终止。运动评测存在未解决项、原已验证分类变化，或漂移专项未成功往返时退出码为 1。已证实的拒止与实际往返分开统计。

可以用 `--sample` 指定装配 ID，`--cli` 指定二进制。运动套件另支持 `--profile short`、`--driver 11.rotation`、`--sign 1` 和 `--list`。例如复测单个驱动：

```sh
python scripts/fusion360/bench_reliability.py --audit local-data/fusion360/reliability-baseline --suite drift --sample 74722_43175bd2 --profile short --driver 11.rotation --sign 1
```

标量驱动走零位、半程、终点、半程、零位。命名驱动走终点、零位。短程为 5° 或 1 mm，长程为 90° 或 10 mm，标量行程裁到边界，无行程一侧发出微小越界探测。几何与限位误差门槛为 1e−7 cm 或 rad，回程门槛为 1e−5 cm 或 rad。标量检查器逐帧重算速度秩。命名坐标沿用原评测的起点驱动后自由度，秩发生变化时的分歧仍需单独复核。

限位扰动选取活动关节度数最高的非固定刚体组，同度时取最小 ID，平移整组 (0.03, −0.04, √0.0075) cm。向 `track --snapshot` 传入原有边界，不增加任何驱动。返回位姿需通过原关节几何、固定件、焊接展开、坐标值和边界校验。用独立速度秩检查等式自由度，另外对等值限位测量锁定后的自由度。单边止点不等同于永久锁定。

## 对比两次测量并复核自由度

下面假定 `run-a` 和 `run-b` 为用相同方向、行程及筛选条件完成的运动评测目录，`ansatz-b` 为第二次测量的可执行文件，Windows 上附加 `.exe` 后缀。

```sh
python scripts/fusion360/compare_reliability.py run-b --before run-a --audit local-data/fusion360/reliability-baseline
python scripts/fusion360/review_motion_dof.py run-b --cli ./ansatz-b --audit local-data/fusion360/reliability-baseline
```

对比目录下的 `unresolved.csv` 只含待查请求。可以按装配、驱动、方向、行程、原始分类或停步原因筛选。
`coreRankWithout`、`coreRankWith`、`coreDofWithout`、`coreDofWith` 对应停步位置同一耦合核心的局部量。
`alternative` 是建议的输入，`altNegative` 和 `altPositive` 是同一行程档该输入在独立新会话中的测量结果。
即便其中一向可动，原目标也可能仍然无法实现。替代试验需要复核原输入实际到达的位置。

轴向锁定和滑轨闭环可以提供有限运动的几何证据。
[轴向不变量](../axial_proof.py) 从源安装帧与刚接沿独立路径求和，使用有理数复算轴向位移。
[滑轨可达区间](../slide_reach.py) 对两类输入分别检查投影极值和三角不等式，包含端点之间的不可达区间。
缺少所需结构或证据相互冲突时，按未证停步保留，不把局部秩或重试次数当作无解证明。

对比工具会核验输入方向、成绩计数与门槛。省略 `--before` 可直接与原始成绩比较。默认在 `run-b/comparison` 输出 `comparison.json`、全部方向 `directions.csv`、成绩变化 `changes.csv` 和新测量中最慢的 50 条 `tail.csv`。只有实际往返通过才计入运动通过。限位、几何拒止和未核实的停步分别列出。耗时为包含 CLI 和独立检查的实测时间，超时记录只反映已等待的时长。比较吞吐时应统一机器、并发度与超时时间。重建目录没有历史耗时，性能对比需提供两次实际测量。

自由度复核工具只重放 `run-b` 中的 `dof_mismatch`，校验二进制 SHA-256 并逐个请求启动独立进程。输出 `run-b/dof-review.json`，每帧记录求解器报告、原评测预期、按当前位姿计算的瞬时自由度及几何误差。判秩仍用相对阈值 1e−10，另列 1e−11 和 1e−9 下的结果以定位敏感帧。命名坐标随参考件旋转，球副采用当前姿态下扭转角的导数。标量驱动保留原树枝消元。汇总中 `dynamicAgreement` 按请求计数，`dynamicMismatches` 与 `sensitiveFrames` 按已接受帧计数。复核仅用于解释差异，原成绩、回程及限位门槛均不变。

## 等级编码

同一装配按关节整数 ID、坐标名字典序排列。每个坐标的四个字符依次为短负、短正、长负、长正。`cycle` 是从零开始的字符下标，`-` 表示未列入旧 15 个多圈案例。`limits` 中逗号分隔的数字为扰动后越界关节，`!` 前缀表示原始姿态越限。`clean` 与 `stopped` 代表扰动后限位都合法，后者的旧零位驱动仍曾停步。`-` 表示无标量限位。只做初始越限对照时 `grades` 也为 `-`。

| 编码 | 原始结果 | 编码 | 原始结果 |
|---|---|---|---|
| `.` | 往返通过 | `d` | 回程漂移 |
| `a` | 主动限位 | `l` | 有证据的被动限位 |
| `g` | 几何边界 | `k` | 坐标锁定 |
| `s` | 未证实的停步 | `r` | 自由度分歧 |
| `n` | 微小行程 | `t` | 超时 |

无需 Gallery 数据的单测：

```sh
python scripts/fusion360/test_reliability.py
python scripts/fusion360/test_limit_repair.py
```
