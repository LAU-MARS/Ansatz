# 旋转接触实验室

用支持 WebGL 的浏览器打开生成的 `local-data/fusion360/lab/rotary.html`。页面内嵌四份输入、Three.js 和 Ansatz WASM，可直接离线运行。可在地址末尾加上 `#cam`、`#gears`、`#ratchet` 或 `#reducer` 选定场景。

## 怎样验证

| 场景 | 操作 | 可以核对的现象 |
|---|---|---|
| [偏心凸轮与滚子顶杆](cam.json) | 拖到 180°，再拖到 360°。取消回位预紧后选择“一步到终点” | 预紧时升程从 0 到 10 mm 再回到 0。自由状态下跨越整圈仍能捕获最高点，回落段滚子与凸轮分离，顶杆留在 10 mm |
| [渐开线外啮合齿轮](gears.json) | 正转后暂停，连续按 −0.1°，查看齿号和接触点 | 主动轮先消除侧隙，从动轮随后反转。单向啮合后主动轮每转过 60°，从动轮反向转过 30° |
| [棘轮与直线棘爪](ratchet.json) | 向前拖到 76° 后反转，再尝试正转 | 越过 30°、60° 两处分度后，反转会在 60° 止逆。重新正转即可离开止逆面 |
| [两级减速器与输出凸轮](reducer.json) | 正转，观察各轴位移。勾选“顶杆限位 6 mm”，再选“一步到终点” | 两级分别为 20 对 40 齿、18 对 54 齿。稳定啮合后每六圈输入对应一圈输出。限位会截停上游两级齿轮，反转能退出 |

勾选回位预紧或行程限位时重建会话。“重置运动”沿用勾选状态并恢复起始位置。正转、反转均可暂停。“一步到终点”只发送一次绝对角度请求。滑杆随已接受的输入位置变化，受阻时红线指向请求位置。棘轮初始角度为 0.1 rad，其他三组的主动轴初始角度为零。零件表显示各轴相对初始位姿的转角，直线从动件显示从最低位置起算的升程。

## 画面与求解边界

- 视图从 `RotarySession.geometry()` 读取局部轮廓、厚度、轴向位置和啮合参数。每次请求只控制第一根轴，其他零件位姿和接触点来自 `snapshot()` 或 `drive(target)` 的结果。
- 红点和箭头表示实际报告中的接触点和法向，虚线表示沿轴向的接触范围。展开接触对可查看世界坐标、法向和间隙。齿轮齿号从零开始，法向侧隙是每对齿轮的设计参数，当前齿面间隙由接触报告单独给出。
- “正视图”便于核对轮廓。“接触特写”切到正视图并聚焦当前接触，多次点击可在传动级之间切换。没有接触时以名义工作区为中心。“分层”沿轴向拉开减速器各级便于观察，不改变关节位置和求解输入。
- 模型为平行固定轴上的准静态接触。支承板、安装孔、轴套、标记、紧固件和弹簧仅用于展示。弹簧示意理想回位，未计算力、摩擦、惯性、磨损或冲击。滚子绕自身的自由自转未求解。
- 轮廓按 Rust 返回的离散点挤出，局部放大后可见采样线段。啮合验证依据求解器的解析齿廓和接触点。

## 原生与 WASM 验证

每次调用 `drive` 的目标是第一根轴的绝对角度，单位为弧度。PowerShell 下可用同一份 JSON 复现正转、反向止逆和继续推进。第二个目标被挡住后仍会执行第三个目标，进程以 1 退出。

```powershell
Get-Content -Raw scripts/rotary_lab/ratchet.json | cargo run -q -p ansatz-cli -- rotary --target 1.3 --target -1 --target 2
Get-Content -Raw scripts/rotary_lab/gears.json | cargo run -q -p ansatz-cli -- rotary --geometry
```

参见[求解决策与限制](../../docs/adr/0018-rotary-contact.md)、[输入](../../schema/rotary-input.schema.json)、[局部几何](../../schema/rotary-geometry.schema.json)和[运动报告](../../schema/rotary-report.schema.json)。

## 本地构建

在仓库根目录运行以下命令。构建使用 Rust、wasm-pack、Node.js 20+、Python 3.10+，复用 [Fusion 360 实验室的打包函数](../fusion360/run.py)，无需下载外部 CAD 文件。

```sh
python -m pip install numpy
npm install --prefix target/fusion360/deps --ignore-scripts --no-audit --no-fund three@0.160.1 esbuild@0.25.12
wasm-pack build crates/ansatz-wasm --release --target web --out-dir pkg-web
python scripts/rotary_lab/build.py
```

[跨端复核](parity.mjs)逐帧比较完整报告，并按齿号复算两侧渐开线。[轮廓检查](check_outlines.py)使用独立多边形引擎检查样例的配对实体截面。Shapely 仅用于这项离线验证。

```sh
cargo build --release --locked -p ansatz-cli
node scripts/rotary_lab/parity.mjs
python -m pip install "shapely>=2,<3"
python scripts/rotary_lab/check_outlines.py
```

有 Chrome 的环境可以直接运行[界面回归](test_page.py)。测试会在离线模式下检查四组机构的可视结果、接触点、侧隙、反向止逆、整链限位、相机控制和窄屏布局。省略 `--screenshots` 可跳过截图。

```sh
python -m pip install playwright
python scripts/rotary_lab/test_page.py --screenshots target/rotary-lab
```
