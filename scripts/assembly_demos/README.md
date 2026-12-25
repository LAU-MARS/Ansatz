# Ansatz Assembly · 可求解的 CAD 装配体

[ModelScope 数据集](https://www.modelscope.cn/datasets/hikane6/ansatz-assembly) · [索引](https://www.modelscope.cn/datasets/hikane6/ansatz-assembly/resolve/master/index.json) · [20 套装配总览](https://www.modelscope.cn/datasets/hikane6/ansatz-assembly/resolve/master/overview.png)

20 个独立示例包括丝杆与定位机构、平面连杆、齿轮与机械臂、空间闭环。均使用原创参数化几何，未打包 Fusion 360 Gallery 数据。空间算例复用 [Ansatz 的参考机构](../fusion360/spatial_cases.py)，将长度换算成 mm，转为 Z 向上。

## 下载一个示例

在本仓库根目录用 Node.js 20+ 运行。无需登录 ModelScope。

```sh
node scripts/assembly_demos/download.mjs --list
node scripts/assembly_demos/download.mjs dual-rssr --preview
node scripts/assembly_demos/download.mjs screw-lift --step
```

输出在当前目录的 `ansatz-assembly/<id>/`。在 CAD 空间导入 `.dcprt` 可重放建模特征与装配实例。加 `--solve` 可用安装在脚本所在目录或其父目录的 `ansatz-wasm@0.6.0` 或 `0.5.0` 跑首个输入的往返测试。下载器核对字节数及 SHA-256，复用匹配的文件，遇到同名但内容不同的文件会停止以保护本地改动。

## dsh-cad 对接

1. 拉取 `index.json`，校验 `schemaVersion === 1`。用 `items[].id` 做主键，用 `title`、`description`、`kinds`、`parts`、`dof` 和 `group` 做筛选与展示。将 `baseUrl` 与各 `files.*.path` 拼接，按需读取 `preview`。项目首次发布的索引约 28 KB。
2. 打开装配时下载 `files.cad`，按 dsh-cad 的文档导入方式重放。每个 `.dcprt` 都包含构造、布尔、装配插入和实例绑定的约束操作。跨 CAD 交换使用 `files.step`。STEP 中保留零件名，导入后实例 ID 可能重排，应按唯一名称重新映射。
3. 驱动时另取 `files.tracking` 作为 `new MotionSession(input)` 的完整输入，读取 `files.metadata` 的 `parts` 和 `drives`。旋转单位 rad，长度 mm。所有实体的初始位姿为单位变换，零位几何已经放在相应的装配坐标。标记 `named` 的驱动用 `driveCoordinate(joint_id, coordinate, target)`，其他用 `drive(joint_id, target)`。
4. 保留会话，按 `result.report.entities[].id` 查 `parts[].id → instance`，用 dsh-cad 的 `rigid3ToInstance` 转成绝对平移与 XYZ 欧拉角，再执行 `assembly_transform`。检查 `ok` 和 `reached`。遇到限位可以展示最后合法位姿及 `stopped`。关闭场景时释放会话。

最初验收使用 dsh-cad 0.18.0 的独立建模进程（提交 `31e8d77`）和 npm 的 0.5.0。该版 dsh-cad 声明的 `ansatz-wasm` 依赖是 `^0.2.0`，使用新约束前需指定 0.5.0 的包目录或升级依赖。现有桥接器提供静态求解，交互连续运动由宿主调用 `MotionSession`。没有修改 dsh-cad 工程或增加界面入口。

## 重新生成与验收

从仓库根目录执行。依赖 Python 3.11+、NumPy、Pillow、Node.js、Rust 和已经构建的 dsh-cad（含 cadorange 内核）。默认读取相邻的 `../dsh-cad/lib`，也可设置 `DSH_CAD_DIR` 为其仓库根目录。`DSH_ANSATZ_WASM` 可指定 npm 包目录。

```sh
python -m pip install numpy pillow
npm install --prefix target/assembly-tools --ignore-scripts --registry=https://registry.npmjs.org/ ansatz-wasm@0.6.0
cargo build --locked --release -p ansatz-cli
python scripts/assembly_demos/build.py
node scripts/assembly_demos/cad.mjs
node scripts/assembly_demos/verify.mjs
python scripts/assembly_demos/preview.py
python scripts/assembly_demos/catalog.py
```

逐帧交叉检查要求 CLI 和 WASM 版本一致。输出目录是 `target/assembly-demos/`。建模进程的三角网格和验证记录位于 `target/assembly-preview/`，不参与分发。更新数据时应重跑全部命令，以免预览或校验结果滞后。脚本不自动上传。

- [cad.mjs](cad.mjs) 从真实文档重放几何与约束，检查体积、三角网格、实例和求解模型，导出 STEP 并回读核对叶节点名称与数量，执行一次驱动和姿态回写。
- [verify.mjs](verify.mjs) 对每个驱动单独从零位运行上界、下界、回零，比较原生 CLI 和 npm WASM 的所有接受子步，检查收敛、运动、固定件和回程偏差。结果保存在各目录的 `validation.json`。
- [catalog.py](catalog.py) 汇总文件校验值。首次发布含 87 个刚体、107 条约束（含固定约束）、35 组驱动和 12,589 个子步。自由度是零位的一阶量，球铰连杆可能保留自旋。
- 这些例子用于几何与运动学集成。螺纹以导程描述，齿形以折线逼近。独立驱动行程测试不保证多输入的任意组合可达、全程无碰撞或可直接制造。
