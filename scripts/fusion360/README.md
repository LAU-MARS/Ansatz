# Fusion 360 三维装配实验室

打开本机 `local-data/fusion360/lab/index.html`。也可以直接打开同目录的
`stage-1.html`、`stage-2.html`、`stage-3.html` 或 `stage-4.html`。每个场景都使用 Gallery
原始 OBJ 网格。拖动底部滑块改变驱动目标，点击播放可自动往返。拖动模型旋转视角，
右键平移，滚轮缩放。切换驱动或归零会恢复源装配，视角复位只重设相机。
网页内嵌 WASM 与模型，打开后无需联网。数据集和派生页面仅供非商业研究，
按 [Fusion 360 Gallery 许可](https://github.com/AutodeskAILab/Fusion360GalleryDataset/blob/master/LICENSE.md) 使用。

| 阶段 | 可交互样本 | 验证方法 |
|---|---|---|
| 1 · 装配评测 | 门锁 `53744_eae4849e`、抽屉 `56713_c077e606` | 分别驱动门把手和锁舌，观察剩余自由度。抽屉按 300 mm 行程运动。点击评测按钮查看 100 个装配 |
| 2 · 连续运动 | 四杆 `60738_365811c2`、铰链门 `53060_44095911`、辊轮 `54660_4b18a395` | 对比单次和连续到 90° 的从动角。输入 110° 检查门停在 90°。半速测试中手柄转 720°，中间辊转 −360° |
| 3 · 增量求解 | 活塞曲轴 `55627_971fde61`、夹爪 `56366_f2495266`、独立辊轴 `54660_4b18a395` | 橙色代表本次参与更新的实例。切换曲轴支承与活塞销，比较更新范围。夹爪可分别驱动左右两组闭环 |
| 4 · 闭环复测 | 脚踏翻盖 `56433_67c97ec6`、双臂连杆 `56344_3a89f085`、活塞曲轴、夹爪、四杆 | 对照直接增量和连续保护。切换 14 个驱动，用“5 帧往返”和“反向往返”观察停步或回程误差。播放过程使用 WASM 返回的实际姿态 |

第二阶段的半速模式是人工更改的传动比，齿面几何没有改动。第三阶段的辊轮没有补传动，
保留原始转动副。活塞样本中未与实例关联的根级网格没有参与绘制或求解。没有为欠约束
机构添加缸壁接触、弹簧力、锁舌联动或防穿透。颜色标记的是计算范围，部分参与计算的
刚体可能没有可见位移。页面耗时包括 JS 与 WASM 间的转换，不包括渲染。

## 从第 04 卷复现

需要 Python 3.10+、NumPy、Node.js 20+、Rust、wasm-pack，以及
`local-data/fusion360/gallery/a1.0.0_04.7z`。完整卷来自 [Gallery Assembly 下载索引](https://github.com/AutodeskAILab/Fusion360GalleryDataset/tree/master/tools/assembly_download)。
在项目根目录依次执行。解压默认使用 PATH 的 `7z` 或 Windows 的 `7zip-bin`，
也可指定 `--seven-zip`。已经解压 JSON 和 OBJ 时可跳过解压。

```sh
python -m pip install numpy playwright
npm install --prefix target/fusion360/deps --ignore-scripts --no-audit --no-fund three@0.160.1 esbuild@0.25.12 7zip-bin@5.2.0
cargo build --locked --release -p ansatz-cli
rustup target add wasm32-unknown-unknown
wasm-pack build crates/ansatz-wasm --release --target web --out-dir pkg-web
python scripts/fusion360/lab.py --extract
python scripts/fusion360/test_bench.py
python scripts/fusion360/bench.py --timeout 35
python scripts/fusion360/bench_incremental.py
python scripts/fusion360/bench_incremental.py --cycles
python scripts/fusion360/bench_tracking.py
python scripts/fusion360/lab.py
node scripts/fusion360/lab_parity.mjs
cargo test --release -p ansatz-core --test motion --test incremental --test tracking -- --include-ignored
python scripts/fusion360/test_lab.py
```

最后一步需要 Chrome，检查 13 个场景的播放、切换、极值驱动、归零、评测筛选和窄屏布局。
四批评测应使用同一份 CLI，生成器会检查其哈希。脚本会重新生成本地同名评测与页面，
原始压缩包不变。所有模型和报告在 Git 忽略的 `local-data/fusion360/`。

## 指标口径与开发版结果

第一阶段扫描了 751 个装配，609 个没有显式关节，42 个只有刚接。余下 100 个合并
普通关节和 as-built 记录。对未接地的联通机构选择参考件，孤立背景保持固定。
嵌套实例按树逐级复合。平面副使用贴合，两个销槽样本以虚拟滑架近似。
坐标原点为导出姿态，长度为 cm，角度为 rad。84 个带限位的关节中，56 个由锚点差
投影换算，21 个由关节坐标系推断初相位，7 个缺少可靠依据，保留零位假设。
每个样本的 `bench/<id>/mapping.json` 内有 `references`、`context`、`warnings`、
`sourceIssues` 和关节的 `limitSource`。有 2 个样本的源几何仍需复核。

独立检查器按世界坐标铰点和轴线计算位置及方向误差，并用瞬时速度兼容矩阵估算初始
与零驱动姿态的自由度。检查器和内核共享输入映射，因此结果只说明映射后的运动学，
不能证明已完全还原 Fusion 的装配语义。导入成功与运动通过分开统计。

| 报告 | 2026-12-15 结果 | 统计单位 |
|---|---|---|
| `bench/summary.json` | 初始姿态与自由度 100/100，通过 83/96，12 个漂移，1 个限位标记 | 每个装配选一个可驱动的关节，4 个无合适驱动 |
| `bench/incremental.json` | 95/96 通过，1 个限位标记，62 个装配发生分量复用 | 相同目标，检查展开后的刚接和未更新刚体 |
| `bench/loops.json` | 6 个装配 35 次直接增量测试，完成 27 次，限位标记 5 次，未收敛 2 次，大步警告 1 次 | 对存在替代路径的每个可驱动关节单独建会话 |
| `bench/tracked.json` | 同方向完成 27 次，被动限位拦截 5 次，几何拦截 3 次。8 次反向对照均完成 | 每个接受的子步都复核，受阻另列，反向测试从零位重新编译 |

每次试验从零开始，以半程、全程、半程、零位完成五帧，单向最多 5° 或 1 mm。
几何检查阈值为 1e−7 cm 或 rad，回程漂移阈值为 1e−5 cm 或 rad，单步任一刚体转动
超过 30° 会报警。大步警告未必是换支。普通路径计时包含每帧启动 CLI，增量路径计时
包含一次启动、编译及五帧，不能用这两组耗时直接计算加速比。

### 第四阶段复测

基线 `14601cf` 的 [35 个驱动](loop_cases.json) 通过 22 个。主测试固定使用 0°、2.5°、5°、2.5°、0°。
下列 14 个驱动涵盖原有的 13 个问题和 1 个在同一批测试中新增发现的路径问题。
直接打开 `lab/index.html` 后可在地址末尾加上表内片段。

| 入口与驱动 | 可复核结果 |
|---|---|
| `#loop-engine/19` 的 Rev19、21 与 `#loop-grip/18` 的 Rev18、21、25 | 5 个回程漂移均已降至容差内。展开刚接后，最大回程位移 6.84×10⁻⁹ cm。临时坐标只参与选解，重新计算原模型的 DOF |
| `#loop-pedal/1` 的 Rev1、3、4、6、10 | 未加限位时，正向 2.5° 会使盖板 Rev24 低于 0°。连续保护在零位拒绝该步。Rev24 的 0° 至 65° 行程依赖导出姿态为零位的假设 |
| `#loop-pedal/8` | 输入 2.5° 使盖板转动约 33.93°，输入 5° 时盖板约 61.13°。五帧测试仍记录两次大于 30° 的端点差值。实际接受的子步最大约 9.55° |
| `#loop-lever/9` 的 Rev9、10 | 正向 2.5° 时两转轴间距需 22.8891 cm，两杆总长仅 22.5166 cm。保留原姿态，可反向运动 |
| `#loop-bar/2` | 正向 2.5° 与 5° 两端能闭合，约 3.67132° 处还差 0.00006003 cm。直接增量漏检，连续保护在五帧复测中保留 2.5°。若从零位直接请求 5°，则保留零位 |

连续会话通过了全部 35 项预期行为检查。原方向完成的 27 项和直接增量完成的 27 项相差
脚踏 Rev8 与四杆 Rev2。主测试与反向对照共检查 230 个接受帧。脚本另为 14 个重点驱动各建
一个新会话，按可行方向连续往返 20 次，复核 1854 个接受帧和每次归零时的误差。
该批样本用于开发与回归，尚未评估未参与开发的装配留出集。

## 接口

普通 `solve` 保留单帧语义。CLI `advance` 接收 [MotionRequest](../../schema/motion-request.schema.json)，
成功后回灌 `report.entities` 和 `phases`。主动目标越界时截断，`reached` 表示是否到达截断后
的目标。停在上次有效帧时退出码为 1。CLI `incremental` 接收
[AssemblyInput](../../schema/assembly-input.schema.json)，无驱动时输出初始报告。
例如 `ansatz-cli incremental --drive 9=0.1 --drive 9=0` 依次输出两行 JSON，
可将 `lab/inputs/engine.json` 作为标准输入。WASM 的 `new AssemblySession(input)`
提供 `snapshot()`、`drive(id, value)` 和 `free()`。构造失败抛出错误信封，其他调用返回信封。
以上接口各自的语义见 [ADR 0009](../../docs/adr/0009-assembly-motion-and-sessions.md)。

连续增量入口 `ansatz-cli track` 接收 [TrackingInput](../../schema/tracking-input.schema.json)，
例如将 `lab/inputs/loop-pedal.json` 作为标准输入，运行
`ansatz-cli track --trace --drive 8=0 --drive 8=0.04363323129985824 --drive 8=0`。
角度为弧度，位移沿用模型单位。每个目标输出一行 [TrackedReport](../../schema/tracked-report.schema.json)，
加 `--trace` 时输出包含每个接受子步的 [TrackedPath](../../schema/tracked-path.schema.json)。
首次受阻时输出最后合法报告并退出 1，工具错误退出 2。WASM 的 `new MotionSession(input)`
提供 `drive`、`driveTrace`、`snapshot` 和 `free`。仅当 `reached` 为真才到达原始目标。
同一会话内其他关节的目标会保留，独立改换驱动时重建会话。详见 [ADR 0010](../../docs/adr/0010-tracked-assembly-motion.md)。

## 早期双样本演示

下文仅描述旧的 `run.py` 路径，保留用于和单帧基线对照。

在浏览器直接打开生成的 `index.html`，用底部滑块驱动装配。拖动画布可以旋转视角，滚轮控制缩放。“仅看传动组”隐藏固定结构，齿轮上的浅色圆点标记转动方向。页面内嵌 Three.js、网格与 Ansatz WASM，打开后无需服务端。每次改变驱动都会调用求解器，画面使用返回的刚体位姿。

数据取自 Autodesk [Fusion 360 Gallery Dataset](https://github.com/AutodeskAILab/Fusion360GalleryDataset) 的 [Assembly a1.0.0 第 04 卷](https://github.com/AutodeskAILab/Fusion360GalleryDataset/blob/master/tools/assembly_download/README.md)。装配子集及衍生演示仅供非商业研究，遵循[原数据许可](https://github.com/AutodeskAILab/Fusion360GalleryDataset/blob/master/LICENSE.md)。下载缓存与输出放在 Git 忽略的 `local-data/fusion360/`。两份适配器针对下表的特定版本和装配，单位为 cm 和 rad。

| 样本 | 原始内容 | 实验处理 |
|---|---|---|
| `54660_4b18a395` 手摇辊轮 | 44 个实例、18 份 OBJ，三根主轴的转动副为 Rev6、Rev3、Rev4 | 从 23 齿的相同齿形得到两组外啮合传动比 −1，补为两条 Ansatz 传动约束。只给 Rev6 输入角度，0–360° 每 2° 一帧，共 181 帧 |
| `53060_44095911` 铰链门 | 固定框、活动门板、Rev1 和 0–90° 限位 | 将两端轴向统一，围绕原装配铰链边开合一次。驱动程序按限位生成 121 帧，核心仍使用等式约束 |

辊轮用原装配变换将零件放到世界坐标，再以三根轴的中心为局部原点。手柄与输入轴按刚接关系合并，另两根轴各自为一个刚体。其余实例留在静态背景中，包括七个独立小托辊。总共求解四个刚体，不能用这组结果推断 44 个独立刚体的求解性能。保留原装配的安装相位，输入齿轮和中间齿轮的初始端面网格存在轻微投影重叠。本实验只检查运动学，未计算齿面碰撞、接触力或动力学。

## 复现

需要 Python 3.10+、NumPy、Node.js 20+、Rust、wasm-pack。首次安装依赖，从项目根目录运行下列命令。

```sh
python -m pip install numpy
npm install --prefix target/fusion360/deps --ignore-scripts --no-audit --no-fund three@0.160.1 esbuild@0.25.12
```

在可编译的引擎目录内构建。此次实验使用 `dfc5653` 的独立源码快照（Ansatz 0.4.0）。若要从根目录重新导出基线到空目录，可运行下列命令。

```sh
git archive --format=zip --output=target/fusion360/engine.zip dfc5653
python -m zipfile -e target/fusion360/engine.zip target/fusion360/engine
cd target/fusion360/engine
cargo build --locked --release -p ansatz-cli
cargo build --locked --release --manifest-path evolve/Cargo.toml -p ansatz-eval
rustup target add wasm32-unknown-unknown
wasm-pack build crates/ansatz-wasm --release --target web --out-dir pkg-web
cd ../../..
```

在仓库根目录运行验证。若项目本身已构建了三份对应产物，可省略 `--engine` 使用工作区构建。

```sh
python scripts/fusion360/run.py --engine target/fusion360/engine --output local-data/fusion360/motion
```

指定的输出目录须为空，省略 `--output` 会自动创建新目录。脚本优先校验现有样本，再查找 `local-data/fusion360/gallery/a1.0.0_04.7z`。无缓存时从原卷读取两段约 3.93 MiB 的数据，按固定偏移解压并核验每个文件的 SHA-256。只下载样本可运行 `python scripts/fusion360/gallery.py`。

## 判断实验结果

- `summary.json` 记录二进制哈希、最大残差、迭代数、独立几何检查、WASM 对照及传动对照实验。
- 每个样本的 `mapping.json` 记录映射、模型和驱动序列。`corpus/NNNN/` 保存每帧热启动输入及预期，`reports.json` 是完整的 CLI 结果，`suite.json` 是 ansatz-eval 双跑与独立几何检查的报告。
- [verify.py](verify.py) 每步只改变驱动目标并回灌上一帧的实体。[parity.mjs](parity.mjs) 逐帧对比 WASM 的对象和 JSON 两个接口与 CLI 结果，数值比较忽略零的符号。页面中的“离线验证”覆盖预设帧，任意拖动时显示当前 WASM 求解诊断。
- [gears.py](gears.py) 逐帧比较三个齿轮的 OBJ 顶点与理论转动轨迹，用顶点转角累计实际行程。单步对照在输入 44° → 46° 时分别保留两条、一条、零条传动关系，预期剩余自由度分别为 0、1、2。无约束的辊轮保持上帧角度是此基线的选解行为。显示的转角为主值，跨过 180° 时会换符号。
- [door.py](door.py) 直接从门板 OBJ 找铰链边，验证每个顶点的圆弧、固定框不动以及回程漂移。任何求解、几何或跨平台对照失败都会使生成命令失败。

可选录制需要 Python Playwright、Chrome 和支持 libx264 的 FFmpeg。以下命令录制两遍辊轮及一遍门板，30 fps，16 秒。每段循环省略重复的末帧。

```sh
python -m pip install playwright
python scripts/fusion360/record.py local-data/fusion360/motion
```
