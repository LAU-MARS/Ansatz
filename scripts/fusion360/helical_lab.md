# C 型夹具的螺旋副与碰撞截停

打开 `local-data/fusion360/lab/helical.html`。三维场景内嵌原夹具四个零件的网格、额外的长方体工件和当前构建的 WASM。渲染只使用求解器返回的位姿。浏览器无需联网或安装 Python、OCCT。

## 交互验收

1. 默认装入 12 mm 工件。点击“夹紧”，工件变红，压头在开口 12 mm 处停止。用“夹口特写”观察接触面。继续回零或输入负圈数，仍保持接触。点击“松开”即可离开工件。
2. 切换到 6 或 16 mm 工件。开口不足时夹具会先松开。点击“请求 60 mm”触发 51.8 mm 行程上限，再把进给直接拖到 0。压头应在首次接触时截停。
3. 点击“端视图”，抓住绿色横销的一端，逆时针拖一圈。进给应增加 1.5 mm。拖动背景可改变观察方向。
4. 选择“无工件”，点击“回零”，再点击“+¼ 圈”。进给应为 0.375 mm。输入 37 mm 时累计角度应为 8,880°。两种驱动共用同一自由度。

原始零位开口约为 0.202544 mm。因此 6、12、16 mm 工件对应的截停进给分别约为 5.797456、11.797456、15.797456 mm。开口按夹具两端面计算，间隙还会扣除工件厚度。

## 检测范围

有工件时，所有驱动都调用 `MotionSession.driveCoordinateGuarded`。内核先按螺旋副导程和原始限位得到可行行程，再由 [ansatz-collision](../../crates/ansatz-collision/src/lib.rs) 连续扫掠压头与工件。Parry 使用从网格提取的同轴圆柱接触带和静止长方体。圆柱绕自身轴线转动不改变占据空间，因此整段轴向扫掠覆盖多圈运动。接触位置由几何查询确定，求解器只执行截短的行程。

本例仅检查接地、沿世界 +Y 的螺旋副上压头与指定工件这一对。工件覆盖压头整个环形端面。没有检查其余零件对、螺纹牙面、任意网格或计算夹紧力。无工件时仍用普通 `driveCoordinate`。初始已重叠的工件会被拒绝，不能以此模拟受压变形。

发生截停时，`result.motion.stopped` 为 `collision`，`reached` 为 `false`。`result.contact` 给出零件 ID、接触点、工件外法向和 `toi`。这里的 `toi` 是实际可用行程中的比例，范围为 0 到 1。精确到达请求终点时也可能恰好接触。

## 数据与导程

Gallery 第 06 卷 `82401_c5e8a654` 的 `Cyl1` 只定义了圆柱副和轴向限位。原始行程为 9.2–61 mm，导出位姿位于下界。保留原输入与[圆柱副回放](reliability_lab.md)，另在实验副本中将 `Cyl1` 替换为 [`helical`](../../docs/adr/0014-helical-joint.md)。导出位姿取相对进给零点，横销与压头沿用源文件的刚接关系。

[生成脚本](helical_lab.py)沿 +Y 轴分别展开螺杆和内孔牙顶的网格采样点，拟合角度与轴向位置的斜率。两次结果均约为 +1.50 mm/圈，因此选用右旋、`lead = 0.15`（模型单位为 cm）。该拟合只针对本件装配，显式提供导程给内核。原始数据未声明螺旋副，既有全库成绩不包含这项修改。

## 本地复现

按[实验室说明](README.md)准备第 06 卷及已校验的清单、7-Zip、Node.js、Rust、wasm-pack、Python、Chrome。在仓库根目录执行以下命令。

```sh
python -m pip install numpy playwright
npm install --prefix target/fusion360/deps --ignore-scripts --no-audit --no-fund three@0.160.1 esbuild@0.25.12 7zip-bin@5.2.0
cargo build --release --locked -p ansatz-cli
wasm-pack build crates/ansatz-wasm --release --target web --out-dir pkg-web
python scripts/fusion360/helical_lab.py
node scripts/fusion360/helical_parity.mjs
python scripts/fusion360/test_helical_lab.py
```

生成的运动学输入位于 `local-data/fusion360/lab/inputs/helical-clamp.json`，碰撞几何由页面按次传入。[跨端检查](helical_parity.mjs)将普通运动与 CLI 逐步对照，再用原始压头顶点和实际求解位姿独立核验 WASM 的截停位置。包含侧向错开、薄于零位开口、重复夹紧和反向松开。[离线交互测试](test_helical_lab.py)检查横销拖动、两种驱动、换件、限位与移动端布局。若需从原实验室切换到本页，准备好其余实验所需的卷后重新运行 [reliability_lab.py](reliability_lab.py)。

网格和派生页面仅在本机使用，遵循 [Fusion 360 Gallery 许可](https://github.com/AutodeskAILab/Fusion360GalleryDataset/blob/master/LICENSE.md)，仅供非商业研究。
