# C 型夹具的螺旋副实时验证

打开 `local-data/fusion360/lab/helical.html`。三维场景内嵌四个零件的网格和当前构建的 WASM，每次操作经 `MotionSession.driveCoordinate` 求解，渲染只使用求解器返回的位姿。浏览器无需联网。

## 交互验收

1. 点击“端视图”，抓住绿色横销的一端，逆时针拖一圈。进给应增加 1.5 mm。反转一圈应回到原位。拖动背景可改变观察方向。
2. 点击“回零”，再点击“+¼ 圈”。从手柄端观察，右旋丝杆逆时针松开，进给为 0.375 mm。
3. 输入 37 mm，累计角度应为 8,880°，即 24 又 2/3 圈。改变旋转圈数或轴向进给都能驱动同一自由度。
4. 点击“请求 60 mm”，上限应停在 51.8 mm。反向运动应离开上限。自由度读数分别表示未施加驱动时的 1 和施加目标后的 0。

开口标注按两端面间距计算，原始网格零位已有约 0.203 mm 间隙。因此 37 mm 的进给对应约 37.203 mm 的开口。当前验证只测运动学和位姿，没有求解接触力。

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

生成的输入位于 `local-data/fusion360/lab/inputs/helical-clamp.json`。[跨端检查](helical_parity.mjs)读取页面实际内嵌的 WASM，逐步对照 CLI，并独立检查四个刚体的平移与旋转。[离线交互测试](test_helical_lab.py)检查横销拖动、两种驱动、限位与移动端布局。若需从原实验室切换到本页，准备好其余实验所需的卷后重新运行 [reliability_lab.py](reliability_lab.py)。

网格和派生页面仅在本机使用，遵循 [Fusion 360 Gallery 许可](https://github.com/AutodeskAILab/Fusion360GalleryDataset/blob/master/LICENSE.md)，仅供非商业研究。
