# Fusion 360 多零件网格碰撞实验

打开 `local-data/fusion360/lab/mesh.html`。页面内嵌四套装配、原始 OBJ 转换成的索引三角网格、Three.js 与本次构建的 WASM。运行时无需网络、Python 或 OCCT。按“推进至接触”或将滑块拖到终点，画面停在最后通过几何检查的求解位姿。用“接触特写”隔离碰撞零件，用“反向退回”验证脱离。点击“一步到终点”可直接测试跨过接触位置的大幅驱动。

## 样本和复测结果

四个样本取自 Gallery 第 04 卷。场景长度单位为 cm，界面换算为 mm。统一截停间隙为 0.001 cm，即 0.01 mm。表中角度是“一步到终点”时的关节读数，接触位置由几何检查求得。渲染只应用求解器返回的位姿。

| 样本与装配 | 网格件数 | 三角面 | 受检对 | 初始接触排除 | 驱动起点 → 请求 | 实际截停 | 接触零件 |
|---|---:|---:|---:|---:|---|---:|---|
| `56366_f2495266` 夹爪 | 26 | 7,518 | 218 | 16 | −40° → 25° | 0.341° | #4 左夹爪与 #20 右夹爪 |
| `56344_3a89f085` 双臂剪切机 | 72 | 125,904 | 1,780 | 35 | 0° → −55° | −29.257° | #2 工作台与 #8 刀架 |
| `56433_67c97ec6` 脚踏桶 | 24 | 40,880 | 185 | 17 | 24° → −24° | −4.937° | #21 握把与 #23 翻盖 |
| `55627_971fde61` 曲轴正常运转 | 150 | 106,526 | 10,580 | 176 | 0° → 360° | 到达 360° | 无新增受检接触 |
| 同一曲轴安装测试挡块 | 151 | 106,538 | 10,707 | 176 | 0° → 360° | 87.550° | #1 活塞与 #153 测试挡块 |

夹爪和提手的起始角由普通求解会话预先设置，预置过程不参与本实验的碰撞验证。剪切机的 #6 实例没有网格。脚踏桶和曲轴的透明外壳仍参与碰撞。

## 曲轴带动活塞

在“多缸曲轴”页点击“运转一周”。输入关节 #9 连接固定轴承 #35 与轴套 #24。轴套与橙色曲轴 #14 刚接，曲柄销带动青色连杆 #80 摆动，蓝色滑杆 #88 和黄色活塞 #1 沿 Y 轴往复。曲柄半径 35 mm，连杆中心距 97.5 mm。曲轴转到 90° 和 270° 时活塞下行约 41.499 mm，180° 时下行 70 mm，360° 时回到起点。其他缸没有同步传动约束。

旧样本缺少滑杆导向，滑杆与上机壳 #31 初始贴合且被整对排除。曲轴带动整条链侧摆后，滑杆穿过机壳。旧版 −23.205° 的活塞与相邻销截停发生在这一干涉之后，不能作为正常运动的验收结果。

[场景生成脚本](mesh_lab.py)只在这个演示中为 #31 与 #88 补充 Y 向移动副 #8088。保留原有旋转输入，求解器计算其余位姿。对网格、索引与初始位姿完全一致的两组重复件，保留有装配关系的 #22 和 #27，去掉孤立副本 #64 和 #145。原始 Gallery 文件和全库评测输入保持不变。

点击“安装测试挡块”会在上机壳上固定一个额外红色网格 #153。活塞底面与挡块顶面初始相距 40 mm，活塞下行 39.99 mm 时触发 0.01 mm 间隙保护。驱动目标仍为一整圈。反向退回可脱离，卸下挡块后重置到无障碍工况。

[独立校验](mesh_parity.mjs)复查旧故障角和每 5° 的整周姿态，按曲柄半径和连杆长度计算预期行程，检查活塞侧偏、连杆倾角和滑杆三角面与导槽上下边界的交线。槽宽取原网格的名义值 15 mm，单侧网格误差容许 0.00005 mm。此检查只针对该导槽。原始行星齿轮与齿圈存在初始齿形干涉，相关配对仍在排除清单内，本实验未验证真实齿面啮合。

## 检查范围

- 每件几何使用自己的局部网格，支持开口面、凹形和分离的多组面。顶点与求解器的刚体原点、轴向及单位必须一致。只检查提供了网格的实体对。
- 同一刚接组自动过滤。四个样本另有 244 对在起始位置即达到间隙阈值或已相交的零件，在本次驱动全程显式排除。可在页面展开列表。排除整个配对会忽略其后续干涉，不能据此判定原装配无初始穿模。构造会话时遇到其他初始表面接触会报错。
- 两个零件可以同时平移、旋转。求解器按子步检查扫掠范围，有疑义时缩步重新求解。单次请求的候选次数与三角形对检测次数包含重试。几何检查返回的接触点是最后安全位姿下两侧见证点的中点。
- 这是三角面级保护。初始完全包含且表面分离、任意非线性子步曲率和连续接触滑移均有额外要求。未实现实体布尔判交、摩擦、接触力或动力学。详见 [ADR 0016](../../docs/adr/0016-mesh-motion-guard.md)。

## 接入

原生接口见 [MeshMotionSession](../../crates/ansatz-collision/src/mesh.rs) 和 [mesh_drive 示例](../../crates/ansatz-collision/examples/mesh_drive.rs)。WASM 初始化后可直接使用以下代码。标量关节传入 `null`，多坐标关节传入驱动坐标名。

```js
const meshes = scene.parts.map(({entity, positions, indices}) => ({entity, positions, indices}))
const session = new MeshMotionSession(scene.input, {
  meshes, exclude: scene.exclude, clearance: scene.clearance
})
try {
  const out = session.drive(scene.driver, scene.channel ?? null, scene.target)
  if (!out.ok) throw Error(out.error.message)
  const {motion, contact, stats} = out.result
  render(motion.report.entities)
  if (motion.stopped === 'collision') console.log(contact.pair, contact.triangles, contact.gap)
} finally {
  session.free()
}
```

交互期间复用同一会话。只有 `motion.reached` 为真时才到达请求位置，其他停止原因还包括限位、求解失败和预算用尽。几何、拓扑或排除清单变化后重建会话。

## 本地复现

按[数据准备说明](README.md)下载并校验第 04 卷，准备 Rust、wasm-pack、Python、Node.js、Chrome 和 7-Zip。已解压 `local-data/fusion360/audit/models` 中原始数据时可跳过解压命令。

```sh
python -m pip install numpy playwright
npm install --prefix target/fusion360/deps --ignore-scripts --no-audit --no-fund three@0.160.1 esbuild@0.25.12 7zip-bin@5.2.0
python scripts/fusion360/lab.py --extract
cargo test --locked -p ansatz-collision --test mesh
cargo build --locked --release -p ansatz-collision --example mesh_drive
wasm-pack build crates/ansatz-wasm --release --target web --out-dir pkg-web
python scripts/fusion360/mesh_lab.py
node scripts/fusion360/mesh_parity.mjs
python scripts/fusion360/test_mesh_lab.py
```

[原生与 WASM 回放](mesh_parity.mjs)读取离线页面内嵌数据，逐对复查显式排除，比较四次请求的完整报告，再以独立的旋转公式检查两侧见证点是否落在对应三角形内。还会对照普通会话、细分驱动与反向回程。[浏览器回归](test_mesh_lab.py)离线检查播放、滑块和大步驱动、相机、接触特写与复位，截图保存在页面同目录。

生成的网格、页面和截图留在本机，遵循项目原有的 [Fusion 360 Gallery 数据使用说明](README.md)。
