# 接触驱动运动实验室

生成后用支持 WebGL 的浏览器打开 `local-data/fusion360/lab/contact.html`。页面内嵌 Three.js、Ansatz WASM 和三个场景，双击即可离线运行。

选择“推进至受阻”，观察推块接触滑块后两者如何运动。再按“反向退回”，推块回到原点，滑块留在受阻位置。用“重置运动”恢复全部初始位置。切换场景也会新建会话。

## 三个实验

所有场景只驱动推块 #2 的水平移动副 #10。长度单位为 mm。下表按推块的 X 坐标列出接触时刻，最后一列给出回撤后滑块的位置。

| 场景和输入 | 首次接触 | 继续推进 | 退回 X = 0 后 |
| --- | --- | --- | --- |
| [单滑块推送](push.json) | X = 2 时推块接触滑块 A | X = 7 时 A 碰到固定挡块 | A 保持 X = 9 |
| [双滑块推送](chain.json) | X = 2 时推块接触 A | X = 3 时 A 接触 B，X = 5 时 B 碰到固定挡块 | A 保持 X = 7，B 保持 X = 9 |
| [斜面顶升](wedge.json) | X = 2 时 45° 斜面接触滑块的下棱 | X = 5 时滑块顶到上方挡块 | 滑块保持 Z = 3 |

拖动位置滑杆可连续改变请求。动画逐帧提交目标，面板显示最近一次请求及其实际位置。“一步到终点”直接请求 X = 10，可与动画的停止位置对照。旋转、缩放或切换到正视图可检查接触位置。

红点为 `ContactSession` 返回的接触点，虚线根据这三个场景的几何尺寸勾勒接触线或接触面。展开接触对可查看世界坐标和法向。“最近的接触变化”列出最近六次接触或分离时的推块位置。推块退回后，滑块与固定挡块之间的静止接触仍会显示。

页面只应用 `snapshot()` 和 `drive()` 所返回的刚体位姿。碰撞形状为各输入的 `boxes`，导轨、标尺、紧固件和倒角只用于显示。实验不模拟重力、摩擦或惯性。

## 在命令行复核

在 PowerShell 中把同一份模型交给原生 CLI。每个目标输出一行 JSON。第一次请求受阻时仍会继续执行第二次请求，最终退出码为 1。

```powershell
Get-Content -Raw scripts/contact_lab/wedge.json | cargo run -q -p ansatz-cli -- contact --target 10 --target 0
```

参见[接触求解语义](../../docs/adr/0017-contact-driven-slides.md)、[输入契约](../../schema/contact-input.schema.json)和[报告契约](../../schema/contact-report.schema.json)。

## 本地构建和回归

在仓库根目录运行。构建需要 Rust、wasm-pack、Node.js 20+ 和 Python 3.10+。打包复用 [Fusion 360 实验页的构建函数](../fusion360/run.py)，无需下载 CAD 数据。

```sh
python -m pip install numpy
npm install --prefix target/fusion360/deps --ignore-scripts --no-audit --no-fund three@0.160.1 esbuild@0.25.12
wasm-pack build crates/ansatz-wasm --release --target web --out-dir pkg-web
python scripts/contact_lab/build.py
```

构建原生发行模式 CLI 后运行[逐步对照](parity.mjs)，检查三个样例的完整报告和独立几何关系。

```sh
cargo build --release --locked -p ansatz-cli
node scripts/contact_lab/parity.mjs
```

安装 Chrome 后可运行[浏览器回归](test_page.py)。它在离线模式下核对滑杆驱动、一步请求、动画、受阻位置、接触点、反向分离和复位，另检查视角切换与手机宽度下的页面布局。省略 `--screenshots` 即可跳过截图。

```sh
python -m pip install playwright
python scripts/contact_lab/test_page.py --screenshots target/contact-lab
```
