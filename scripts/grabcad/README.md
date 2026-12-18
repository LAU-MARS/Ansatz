# GrabCAD 双轴转台装拆实验室

这组示例用真实 STEP 零件回答两个问题。端盖被谁挡住了？螺钉旋出多少圈后才能沿轴线拿走？

[Martin Allemann 的五轴 CNC 双轴转台](https://grabcad.com/library/table-for-5-axis-cnc-with-2-rotary-axis-1)也在[作者的 CAD 仓库](https://github.com/mallemann/ac-rotary-table/blob/19028bbda0c3fb6a297fb9d8fe7e418c4830d389/cad/README.md)提供中性 STEP。脚本固定使用该仓库的 [ABC-Table-BG.step](https://github.com/mallemann/ac-rotary-table/blob/19028bbda0c3fb6a297fb9d8fe7e418c4830d389/cad/step/ABC-Table-BG.step)，下载后检查 SHA-256。记录的摘要为 `6d7bb5c071ae37b8c835290507d687f190936dfa287c7a63843e0b8d39587b27`。

作者单独说明了[第三方外购件](https://github.com/mallemann/ac-rotary-table/blob/19028bbda0c3fb6a297fb9d8fe7e418c4830d389/cad/README.md#third-party-parts)的权属。STEP 缓存在 `target/grab-source/`，带网格的页面、截图与报告只在本地生成。

## 生成和查看

在仓库根目录运行。需要 Rust、Node.js、Python 3.10+、NumPy 和 Open CASCADE 的 OCP 绑定。本机验证环境为 Python 3.11、NumPy 2.4.6、OCP 7.7.2.1。已有相应依赖时可以跳过安装。下面的 npm 目录与 Fusion 实验室共用。

```sh
python -m pip install numpy cadquery-ocp==7.7.2
npm install --prefix target/fusion360/deps --no-save three@0.160.1 esbuild@0.25.12
cargo build --release --locked -p ansatz-cli
python scripts/grabcad/run.py
```

用支持 WebGL 的浏览器直接打开 `local-data/grabcad/lab/index.html`。离线页面内嵌网格、Three.js 和经验证的轨迹。第一次生成需要联网获取 STEP，也可通过 `--step` 指定同一份文件。其他可选项有 `--cli`、`--deps`（node_modules 目录）和 `--output`。

1. 在右轴承座第一步点「跟随零件」，播放拆卸，观察每圈 0.7 mm 的进给。离开螺孔后，圈数保持不变，零件沿轴线移走。
2. 点第五步，拖动时间轴并旋转视角，查看端盖后的轴承。打开「初始轮廓」可对照装配位置。
3. 切换到左轴承座，观察正面拆完后翻到背面。手动旋转会关闭自动跟随，「适配视图」可恢复。
4. 点「装配」从当前位置沿原轨迹回装。在已完全装配时点击会先跳到拆完状态。

## 两个验证样例

整个 STEP 有 93 个实体。本实验将两侧轴承座分别作为独立工位，保留源文件的零件序号、坐标和毫米单位。右侧只选择端盖和轴承相关零件。右侧底脚螺钉 47–50 在源模型中未伸入座体，未纳入螺纹验证。

| 工位 | 固定件 | 规划得到的拆出顺序 | 动作 | 原始帧 |
|---|---|---|---:|---:|
| 右侧 | 38 | 41–44 沉头螺钉 → 40 端盖 → 39 径向轴承 | 16 | 2,208 |
| 左侧 | 29 | 35–37 内六角螺钉 → 34 端盖 → 30 角接触轴承 → 32–33 底脚螺钉 → 31 底脚 | 21 | 4,413 |

[geometry.py](geometry.py) 读取装配层级、变换和面三角网格。给定 ±Z 拆出方向，在 XY 上用 0.25 mm 网格比较移动件尾面和其余零件前面的高度。相邻 2×2 个点均超过 0.025 mm 时记录阻挡。9 颗 M4 螺钉和螺孔在 STEP 中用互相重叠的光圆柱表示，仅在指定旋出方向豁免对应孔半径 2 mm 内的重叠。

[run.py](run.py) 将几何阻挡集传给 `plan`。左侧额外指定取出轴承后再拆背面两颗底脚螺钉，便于只翻面一次。规划器选择当前可行的最短行程，平局按 ID 和方向排序。每件取走后退出场景。35 mm 是相对初始装配包围盒的终点间距。

宿主根据计划生成 `sequence` 输入。螺钉采用右旋、导程 0.7 mm/圈的螺旋副假设，以螺钉末端离开座体表面为脱离点。端盖、轴承和底脚由移动副导向。这些约束和允许方向由样例声明，STEP 仅提供几何和初始位姿。动画的时长用于观看，没有对应的速度、力矩或惯性模型。

**验证范围**仅覆盖上述独立工位。网格采样可能漏掉薄障碍，未检查螺钉旋转扫掠、工装空间、取走后的停放位置、整机干涉或接触动力学。

## 接口和复核

生成目录下 `inputs/` 保存左右两套输入和原始报告，每套有 `plan` 和 `sequence` 两组。可在支持输入重定向的 shell 中重跑。

```sh
target/release/ansatz-cli plan < local-data/grabcad/lab/inputs/right.plan.json
target/release/ansatz-cli sequence < local-data/grabcad/lab/inputs/right.sequence.json
```

- [规划输入](../../schema/plan-input.schema.json)与[规划报告](../../schema/plan-report.schema.json)使用零件 ID。省略 `blockers` 时使用扫掠包围盒。显式列表覆盖该方向的检查，空列表表示宿主判断路径畅通。
- [动作输入](../../schema/sequence-input.schema.json)与[轨迹报告](../../schema/sequence-report.schema.json)使用模型实体 ID 和约束 ID。`drive` 通过连续求解器生成子步，`release` 在帧边界移除约束，`translate` 仅平移已完全脱离的刚体。每段记录变化刚体的绝对位姿，旋转使用弧度旋转向量。显示层对相邻姿态做四元数球面插值，合并 9 个重复的脱离边界帧。
- CLI 成功退出 0，受阻时退出 1 并在 stdout 返回 `complete=false` 和已完成前缀，非法输入退出 2 并在 stderr 返回错误。WASM 的 `plan(input)` 和 `sequence(input)` 返回标准信封。受阻时仍为 `ok=true`，读取 `result.blocked` 查看原因。
- Rust 可从 `final_poses` 开始消费 `SequenceReport::assembly_segments()`。逆序遇到 `release` 时，宿主可根据原始步骤恢复约束。回装使用同一组已接受姿态，不独立求解插入路径。详见 [ADR 0015](../../docs/adr/0015-disassembly-planning-and-playback.md)。

[verify.py](verify.py) 随生成器执行。它对照固定的阻挡关系检查先后顺序，从位姿独立展开旋转角，复核导程、横向漂移、脱离点、行程和逆序回装。另可运行两类测试。

```sh
python scripts/grabcad/verify.py
wasm-pack build crates/ansatz-wasm --release --target nodejs --out-dir pkg-node --out-name ansatz_wasm
node scripts/grabcad/parity.mjs
python -m pip install playwright
python scripts/grabcad/test_viewer.py --channel chrome
```

[parity.mjs](parity.mjs) 比较原生 CLI 与 WASM 的两套完整报告。[test_viewer.py](test_viewer.py) 使用已安装的 Chrome 离线检查桌面和手机布局、轨迹读数、正反播放、切换样例和相机控制，生成 `preview.png`。
