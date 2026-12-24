# Fusion 360 三维装配实验室

[多零件网格碰撞实验](mesh_lab.md)使用 `local-data/fusion360/lab/mesh.html`。在夹爪、双臂剪切机、脚踏桶提手和多缸曲轴上体验自动截停、接触特写与反向脱离。曲轴页默认运转一周，黄色活塞上下往复 70 mm，安装测试挡块后可验证碰撞截停。

[螺旋副夹具实验](helical_lab.md)使用 `local-data/fusion360/lab/helical.html`。拖动横销或输入进给量，WASM 内核实时求解四个零件的位姿。

[可靠性对照页](reliability_lab.md)使用 `local-data/fusion360/lab/reliability.html`。
四个装配分别演示多圈回程、圆柱滑移上限、扰动后的限位修复和闭环奇异区折返。
页面嵌入原生 CLI 求解帧，支持旋转视角、逐帧对比与轮廓叠加。全卷评测可按[冻结基线](reliability/README.md)复现。

体验真实的摆缸飞轮、球头支架和多自由度驱动，打开 `local-data/fusion360/lab/stage-6.html`。
体验参数化空间闭环与多分支追踪，打开 `local-data/fusion360/lab/stage-5.html`。
第五阶段使用原创参数化参考装配，可以[独立构建](#第五阶段空间闭环)，无需下载 Gallery。
前四阶段使用 Gallery 原始 OBJ 网格，入口为同目录的 `index.html` 或 `stage-1.html`
至 `stage-4.html`。Gallery 数据集和派生页面仅供非商业研究，
按 [Fusion 360 Gallery 许可](https://github.com/AutodeskAILab/Fusion360GalleryDataset/blob/master/LICENSE.md) 使用。

网页内嵌 WASM 与模型，打开后无需联网。拖动底部滑块改变驱动目标，点击播放可自动往返。
拖动模型旋转视角，右键平移，滚轮缩放。视角复位只重设相机。

| 阶段 | 可交互样本 | 验证方法 |
|---|---|---|
| 1 · 装配评测 | 门锁 `53744_eae4849e`、抽屉 `56713_c077e606` | 分别驱动门把手和锁舌，观察剩余自由度。抽屉按 300 mm 行程运动。点击评测按钮查看 100 个装配 |
| 2 · 连续运动 | 四杆 `60738_365811c2`、铰链门 `53060_44095911`、辊轮 `54660_4b18a395` | 对比单次和连续到 90° 的从动角。输入 110° 检查门停在 90°。半速测试中手柄转 720°，中间辊转 −360° |
| 3 · 增量求解 | 活塞曲轴 `55627_971fde61`、夹爪 `56366_f2495266`、独立辊轴 `54660_4b18a395` | 橙色代表本次参与更新的实例。切换曲轴支承与活塞销，比较更新范围。夹爪可分别驱动左右两组闭环 |
| 4 · 闭环复测 | 脚踏翻盖 `56433_67c97ec6`、双臂连杆 `56344_3a89f085`、活塞曲轴、夹爪、四杆 | 对照直接增量和连续保护。切换 14 个驱动，用“5 帧往返”和“反向往返”观察停步或回程误差。播放过程使用 WASM 返回的实际姿态 |
| 5 · 空间闭环 | 十字轴万向节、球面摇杆、异面轴四杆、双环联动、窄区间复测 | 同一输入角下切换或叠加装配分支，检查整转、往返和跨越不可达区的停步 |
| 6 · 多轴驱动 | 摆缸与飞轮、VIVE 球头支架、平面转盘、双螺钉支架、六柱安装板 | 分别驱动转角、轴移、面内位移与球副扭转角，复核锁定、止点和分支 |

第二阶段的半速模式是人工更改的传动比，齿面几何没有改动。第三阶段的辊轮没有补传动，
保留原始转动副。活塞样本中未与实例关联的根级网格没有参与绘制或求解。没有为欠约束
机构添加缸壁接触、弹簧力、锁舌联动或防穿透。颜色标记的是计算范围，部分参与计算的
刚体可能没有可见位移。页面耗时包括 JS 与 WASM 间的转换，不包括渲染。

## 第五阶段空间闭环

### 独立构建与交互

需要 Python 3.10+、Node.js 20+、Rust 和 wasm-pack。在仓库根目录运行以下命令。
已生成本地页面时可以直接打开。完整的 `lab.py` 构建也会生成第五阶段。

```sh
python -m pip install numpy
npm install --prefix target/fusion360/deps --ignore-scripts --no-audit --no-fund three@0.160.1 esbuild@0.25.12
rustup target add wasm32-unknown-unknown
wasm-pack build crates/ansatz-wasm --release --target web --out-dir pkg-web
python scripts/fusion360/spatial_lab.py
```

打开 `local-data/fusion360/lab/stage-5.html`，通过顶部按钮选择装配，也可在地址末尾加片段。
播放只改变橙色输入轴的目标角。页面用 WASM 的 `MotionSession.driveTrace` 返回的刚体位姿
绘制装配，轨迹取自接受的子步。侧栏显示实际输入、输出连续相位、分支余量、剩余自由度和残差。

| 地址片段 | 可复现实验 |
|---|---|
| `#cardan` | 两轴夹角 30°。播放整转，观察输出角随输入非匀速变化。切换正负支，金色端盖标出的输出方向相差 180° |
| `#rocker` | 球面摇杆从零位正向约 34.106° 到达第一处奇异边界。点击“尝试 180°”，再从零位向负方向拖至 −180°，比较同一终点的两条路径 |
| `#rssr` | 异面轴四杆从零位正向约 37.329° 到达第一处边界。拖至 25° 后点击“叠加另一分支”，比较两根输出摇臂的位置 |
| `#dual` | 同一输入驱动两个独立闭环。按右环、左环顺序依次尝试四种符号组合，检查 R4 和 R7 的输出角。紫色对照同时反转两环的符号 |
| `#narrow-rssr` | 归零后点击“尝试 5°”。0°、2.5°、5° 都可单独闭合，但约 2.1084° 至 2.1656° 之间无法通过。2.137° 处杆长差 5 nm，求解器应在零位拒绝整次请求 |

滑块显示请求角，受阻时以“实际输入”和模型保留的姿态为准。滑块上的不可达区由 Python
独立计算，仅作标注。点选分支会新建会话，从零位选择对应解，再追踪到当前实际输入。
“归零”保留所选分支。叠加时紫色装配由第二个会话在同一实际输入下求解。
显式切换分支属于重新装配，连续运动过程中不能靠跳支穿过奇异位置。

### 识别、选解与适用范围

内核在合并刚接的图上寻找包含主动转动副的四边闭环。R 表示转动副，S 表示球副。
对于固定机架、各有独立连杆和输出件的闭环，可从指定分支构造候选位姿，再校验约束和限位。
多个闭环可以共用输入轴。共用其他构件的复杂网络仍需数值追踪，不能据此推断任意空间机构都能枚举全部装配解。

- **球面 4R** 要求四根转轴共点。固定输入后，输出侧的连杆轴方向由单位球上两个小圆的交点确定。
  内核检查输入行程两端和区间内的三角函数极值，识别两解合并或无解的区间。
- **RSSR** 用输出球心的圆轨迹与定长连杆约束的球面求交。内核利用闭合判别式的二阶导数界
  递归检查行程，避免漏掉两端都能闭合的窄间隙。每根连杆绕两球心连线仍可自转。
  因此给定输入后，球面 4R、单 RSSR、双 RSSR 分别保留 0、1、2 个自由度。

报告的 `branches` 按 `joints` 四元组排序，依次为主动副、输入到连杆、连杆到输出、输出到机架。
`side` 为有向几何量的符号（±1，奇异时为 0），与视角无关。`margin` 取值 0 至 1，
表示球面传动角或两球心在输出圆平面投影后所夹角的正弦绝对值。趋近 0 表示接近退化，
不代表剩余可转角。这里只检查运动学，未验证实体干涉、接触、受力或动力学。

### 独立验证

下面的命令使用同一份源码构建的 release CLI 和上面的 `pkg-web`。最后两行是可选浏览器测试，
需要本机 Chrome。生成的输入和数值报告位于 `target/fusion360/spatial/`，与 Gallery 评测分开。

```sh
cargo build --locked --release -p ansatz-cli
python scripts/fusion360/spatial_cases.py
python scripts/fusion360/test_spatial.py
python scripts/fusion360/bench_spatial.py
python scripts/fusion360/bench_spatial.py --repeat-turns 20
python scripts/fusion360/stress_spatial.py
node scripts/fusion360/spatial_parity.mjs
python -m pip install playwright
python scripts/fusion360/test_spatial_lab.py
```

将 `dual.json` 作为标准输入传给 `target/release/ansatz-cli track --trace --branches=1,-1 --drive 1=0 --drive 1=0.5`，
可复现右正、左负的双环运动，命令行角度为弧度。WASM 对应调用为在新会话首次驱动前
执行 `selectBranches(1, [1, -1])`。不指定时沿初始装配分支运动。

| 检查 | 范围与开发版结果 |
|---|---|
| [参考基准](bench_spatial.py) · `report.json` | 4 套参考机构、4 套改变尺寸与世界坐标的变体、1 个窄区间反例。22/22 条分支轨迹符合预期，逐帧核查 4,478 个接受子步，另验证 10 次跨不可达区请求原地停止 |
| [整转往复](bench_spatial.py) · `turns.json` | 万向节和双环联动的 6 种分支配置，各在同一会话连续重复 20 轮 0° → 360° → 0° → −360° → 0°。34,566 个接受子步全部通过，最大回程偏差约 3.17e−12 cm 和 5.86e−11 rad |
| [随机压力测试](stress_spatial.py) · `stress.json` | 默认 `--seed 19 --per-kind 80`，160 套几何、320 条分支轨迹。240 次到达，80 次按预期停止。覆盖独立局部坐标、轴向偏移、关节端点反序及世界轴对齐的刚接成员 |
| [跨平台对照](spatial_parity.mjs) | 对比 5 个页面样本、12 种分支组合的 CLI 与 WASM 轨迹、分支和停止原因 |
| [浏览器测试](test_spatial_lab.py) | 检查分支区分、叠加、播放、反向、归零、拒绝跨越不可达区及窄屏显示，截图保存到页面目录 |

参考基准从输出圆上的三个角度重建长度误差的正弦函数，独立求出两支的输出位置，
逐帧复算世界坐标锚点、轴向、分支、相位与瞬时自由度。几何阈值为 1e−7 cm 或 rad，
回程阈值为 1e−5 cm 或 rad。RSSR 回程按球心位置判断，连杆自转另行记录。
随机测试在每段行程上独立取 251 个采样点。发现负间隙能说明存在不可达位置，
所有采样点均可达也无法证明整段连续可达。上述数字只统计合成机构，不计入 Gallery 通过率。

## 第六阶段多自由度驱动

第六阶段使用第 04 卷的原始 OBJ。滑块输入交给本机 WASM 的 `MotionSession`，
绘制每个接受子步的零件位姿。界面用度和 mm，CLI 输入用 rad 和 cm。
点击关节的一个坐标才施加目标，在树上切换时保留其他已施加的目标。
“重置装配”重新编译会话，释放驱动。滑块的显示范围是演示范围。

| 装配 | 建议复测 |
|---|---|
| `61004_4d478625` | 选择 `Rev1`，切换正负装配分支，分别整转。改用 `Rev6`，先到 22° 再尝试 35°。二者之间有奇异边界，后一个请求应原位停止。试验 `Cyl5.rotation` 和 `Cyl8.slide`，另两个坐标在该闭环中锁定 |
| `62355_3e810bc9` | 依次调节球副三个轴的扭转，观察剩余自由度由 3 减到 0，球心保持重合 |
| `57157_92f889bf` | 移动平面转盘的 U、V 并绕法向旋转，检查面内位置和角度 |
| `55247_13a4b5ed`、`57874_65a5dd8b` | 逐个调节螺钉的滑移和转角。源装配给出圆柱副，没有额外添加螺纹传动 |

两转轴平行且恰好一条圆柱轴平行的 RCCR 回路支持整个输入区间预检。
手动选支使用转动副，改用圆柱副时从初始装配继续。锁定坐标返回 `locked_coordinate`，
奇异边界返回 `singular`。另一分支可能使活塞脱离缸体，当前没有接触、碰撞或动力学检查。
详见 [ADR 0012](../../docs/adr/0012-assembly-coordinate-drives.md)。

生成页面后，可用下面的命令复测同一装配。每条命令独立启动会话。

```sh
target/release/ansatz-cli track --trace --drive 5.rotation=6.283185307179586 < local-data/fusion360/lab/inputs/coordinate-rccr.json
target/release/ansatz-cli track --drive 8.slide=1 --drive 8.slide=0 < local-data/fusion360/lab/inputs/coordinate-rccr.json
target/release/ansatz-cli incremental --drive 1.u=0.1 --drive 1.rotation=0.2 < local-data/fusion360/lab/inputs/coordinate-plane.json
```

在 WASM 中使用 `coordinateValue(id, name)` 和 `driveCoordinate(id, name, target)`。
`MotionSession.driveCoordinateTrace` 另返回逐步位姿。和其他会话方法一样，先检查 `ok`，
再读取 `result`。已施加的目标及实测值保存在增量报告的 `coordinates` 数组中。

## 下载并核验全部装配卷

[官方 Assembly a1.0.0 下载索引](https://github.com/AutodeskAILab/Fusion360GalleryDataset/tree/master/tools/assembly_download)
包含 00 至 10 共 11 卷。默认目录为 `local-data/fusion360/gallery`，下载器重用已校验的本地卷，
按分块续传，检查 S3 长度和分段 ETag，并记录完整文件 SHA-256。请勿同时向同一分卷写入。
带 `--extract-to` 时需要 7-Zip，会测试整个归档并解出每个装配的 `assembly.json`，
核对元数据 CRC，按装配 ID 去重，记录缺卷、重复和关节类型。网格保留在原始压缩包。

```sh
python scripts/fusion360/download_assembly.py --extract-to local-data/fusion360/volumes
python scripts/fusion360/download_assembly.py --status
```

`volumes/inventory.json` 仅统计完成校验的卷。全库清点与下面的固定第 04 卷求解基准分别记录。
缺少显式关节的装配交由外部装配基座模型理解，Ansatz 只处理明确给出的几何约束。

安装 NumPy 并构建 release CLI 后，使用以下命令对已校验卷做默认驱动检查。

```sh
python scripts/fusion360/bench_volumes.py
```

可在命令末尾指定卷号，例如 `8 9 10`。结果在 `local-data/fusion360/volume-checks/`。
`summary.json` 只汇总同一求解器和对应原卷哈希的结果。每个活动装配选一个默认输入，
单方向短往返，保留每次原始结果。与第 04 卷全坐标回归相比，这里不以反向运动替代默认输入。

- `unmapped_limits` 表示源数据启用了尚未映射的多轴或销槽行程限制，暂停该装配的运动评测。
- `initial_limit` 表示按当前参考和零位换算，初始位置在限位外。应先复核坐标基准。
- `range_unresolved` 表示默认驱动未找到足够的合法试验行程，例如上下限都为零。
- `blocked_limit` 和 `blocked_geometry` 代表有独立证据的停步。多个从动关节可同时触限，
  对照试验会依次移除发生拦截的限位，要求原始位姿复算的越界关节集合完全一致。
- `mapping_error`、`motion_error`、`timeout`、`unverified_stop` 等保留为待排查记录。

### 2026-12-16 全卷检查

11 卷共 20,226,501,350 字节。完整 7z 测试、分段 ETag 和元数据 CRC 均通过。
共有 8,251 个不同装配 ID，6,567 个无显式关节，521 个只有刚接，1,163 个含活动关节。
按一次默认输入检查，1,072 个完成短往返，占活动装配的 92.2%。该口径包含第 04 卷，
每个装配只选一个输入，不能用于推断其他坐标或整段行程的成功率。

| 其余 91 个装配 | 数量 | 复核方向 |
|---|---:|---|
| 关节限位未映射 | 51 | 圆柱副、球副或销槽副的分量限位及零位 |
| 初始位置超出映射限位 | 10 | 复核参考方向、初始相位和导出坐标 |
| 默认输入未找到可测行程 | 5 | 检查零行程和其他可动输入 |
| 关节端点缺失 | 1 | 第 00 卷 `21941_1a683ec2` 的 Slider16 两端都缺少实例引用 |
| 回程漂移 | 15 | 检查剩余自由度、分支延续和回零策略 |
| 未经独立证实的停止 | 6 | 5 个未收敛和 1 个缺少独立证据的奇异标记 |
| 被动限位已证实 | 3 | 包括第 10 卷 `144534_3b4fdb09` 的 Rev12 和 Rev15 同时触限 |

每项未完成记录保存在 `volume-checks/summary.json` 的 `exceptions`，对应的逐卷结果保留驱动、
映射警告和原始元数据摘要。第 04 卷已用于开发，其余卷的抽查也用于改进适配和评测，
这批数据不作为独立盲测分数。

### 圆柱副限位复测

11 卷有 42 个装配启用了圆柱副限位。适配器从两个安装帧的轴向间距扣除安装偏移，
从横轴夹角扣除安装角，再根据原始上下限确定唯一圈数。若两端轴向相反，滑移和转角
都要反向。34 个装配具备转换证据，共有 60 个受限圆柱副，包含 57 个滑移分量和
25 个转角分量。另 8 个装配保留在 `unresolvedAssemblies`，禁止按无界运动送入跟踪器。
转换基于导出的几何数据，尚未在 Fusion 宿主中逐件确认。

在仓库根目录构建 release CLI 并核验全部装配卷后，分别执行两套复测。

```sh
python scripts/fusion360/bench_cylinder_limits.py --suite bounds
python scripts/fusion360/bench_cylinder_limits.py --suite short
```

- `bounds` 检查受限分量的两侧。非零端点要到达并回零，越界请求要停在对应端点，
  单侧无界时向无界方向做短行程。共 218 次，其中 151 次请求越界。
- `short` 遍历这 34 个装配的全部 393 个候选坐标，正反向分别启动新会话，共 786 次。
- 主动拦截必须匹配关节 ID、坐标和实测端点。被动圆柱副拦截须从最后合法位姿重放，
  临时解除所报分量的限位，按原方向试走最多 0.0001 cm 或 0.001°，必要时再试半步。
  独立检查器由位姿复算原始坐标越界、几何误差和自由度，要求实际越界集合与解除的
  限位相符。无法证明的停步保留为 `unverified_stop`。

结果写入 `local-data/fusion360/cylinder-bounds.json` 和 `cylinder-short.json`。
出现未证停步、求解错误或越界请求未按预期拦截时，脚本在写出结果后返回非零退出码。
这两套复测独立于第 04 卷原有门槛。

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
python scripts/fusion360/bench_drives.py
python scripts/fusion360/bench_coordinates.py
python scripts/fusion360/check_p0.py
python scripts/fusion360/lab.py
node scripts/fusion360/lab_parity.mjs
node scripts/fusion360/coordinate_parity.mjs
cargo test --release -p ansatz-core --test motion --test incremental --test tracking --test spatial --test coordinates --test cylindrical_loop -- --include-ignored
python scripts/fusion360/test_coordinate_lab.py
python scripts/fusion360/test_lab.py
```

浏览器测试需要 Chrome，检查播放、切换、极值驱动、归零、评测筛选和窄屏布局。
各批评测应使用同一份 CLI，生成器和回归脚本会检查其哈希。脚本会重新生成本地同名评测与页面，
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

| 报告 | 2026-12-16 结果 | 统计单位 |
|---|---|---|
| `bench/summary.json` | 初始姿态与自由度 100/100，通过 83/96，12 个漂移，1 个限位标记 | 旧单帧模型只选转动副或移动副，另 4 个由会话接口覆盖 |
| `bench/incremental.json` | 99/100 通过，1 个限位标记，64 个装配发生分量复用 | 每个装配选择一个坐标，检查展开后的刚接和未更新刚体 |
| `bench/loops.json` | 6 个装配 35 次直接增量测试，完成 27 次，限位标记 5 次，未收敛 2 次，大步警告 1 次 | 对存在替代路径的每个可驱动关节单独建会话 |
| `bench/tracked.json` | 同方向完成 27 次，被动限位拦截 5 次，几何拦截 3 次。8 次反向对照均完成 | 每个接受的子步都复核，受阻另列，反向测试从零位重新编译 |

每次试验从零开始，以半程、全程、半程、零位完成五帧，单向最多 5° 或 1 mm。
几何检查阈值为 1e−7 cm 或 rad，回程漂移阈值为 1e−5 cm 或 rad，单步任一刚体转动
超过 30° 会报警。大步警告未必是换支。普通路径计时包含每帧启动 CLI，增量路径计时
包含一次启动、编译及五帧，不能用这两组耗时直接计算加速比。

### 全关节回归

原有 500 个标量驱动包含 385 个转动副和 115 个移动副，计入两个销槽副分解出的坐标。
新增 167 个候选坐标来自 40 个圆柱副、18 个平面副和 11 个球副。每个坐标分别从初始位姿试验。
启用限位的方向测试到映射端点。零位已在主动限位时另做越界请求。无界方向采用有限探测，
最大 360° 或 10 cm。多自由度关节在本卷未启用限位。角度通过整转测试不能推导出无限行程。

| 试验 | 完成往返 | 主动限位 | 被动限位 | 几何拦截 | 闭环锁定 |
|---|---:|---:|---:|---:|---:|
| 原有 500 个坐标，5° 或 1 mm | 492 | 0 | 5 | 3 | 0 |
| 原有 500 个坐标，90° 或 1 cm | 486 | 0 | 5 | 9 | 0 |
| 原有 500 个坐标，双向端点或有限探测 | 898 | 68 | 6 | 28 | 0 |
| 新增 167 个坐标，双向短行程 | 330 | 0 | 0 | 0 | 4 |
| 新增 167 个坐标，双向有限探测 | 328 | 0 | 0 | 2 | 4 |

原有坐标的短行程和长行程另有 8 次、14 次受阻后的反向对照。两组共 2,690 条请求，
其中 2,543 条完成往返，147 条按证据分类停止。所有 100 个活动装配都至少完成一条短往返。
例如 `56433_67c97ec6` 的默认正向触及从动 `Rev24` 限位，反向完成。正反向独立记录。

[check_p0.py](check_p0.py) 复核 100 个默认驱动、映射和 CLI 哈希、测试范围、方向与逐项结局摘要。
结果写入 `bench/p0.json`，明细见 `drives.json`、`coordinates.json`。遇到未收敛、无证据停步、
回程漂移或缺记录时返回非零状态。核对变化后才能更新 [结局摘要](p0.sha256)。
CI 使用合成装配和模拟下载，不分发 Gallery 文件。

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
