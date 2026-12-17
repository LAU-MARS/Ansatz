# Fusion 360 装配可靠性回放

用浏览器直接打开 `local-data/fusion360/lab/reliability.html`。页面内嵌原始 OBJ 转换出的网格、
真实求解位姿和独立检查结果。拖动模型旋转视角，右键平移，滚轮缩放。播放、逐帧和点击图表
仅切换预先算好的帧。要改驱动目标，需修改 [生成器](reliability_lab.py) 的 `inputs` 并重新求解。
已有 [WASM 交互实验室](README.md) 仍从 `index.html` 进入。

在 `#limits` 中可对比[同一夹具的螺旋副实时求解](helical_lab.md)。先生成 `helical.html` 再生成本页即可显示入口。原始 `Cyl1` 的滑移和转动保持独立。

| 地址片段 | Gallery 装配 | 建议操作 |
| --- | --- | --- |
| `#drift` | 00 卷 `21009_907a2a95` | Rev1 驱动 0° → 2.5° → 5° → 2.5° → 0°，连续 20 圈。打开“叠加初始轮廓”，分别点第 1、10、20 圈，比较回到零位后的原点偏差。 |
| `#limits` | 06 卷 `82401_c5e8a654` | 请求 Cyl1.slide 滑移 60 mm。源装配位于 9.2 mm 下界，距 61 mm 上界还有 51.8 mm。切换“移除限位”，观察同一版内核的无界对照。 |
| `#repair` | 10 卷 `143450_866557c2` | 来自 89 个扰动后越限反例。后盖平移 1 mm，分别从相同扰动输入修复。无界解满足几何关系但偏离锁定位 0.4 mm。带限位时核对几何自由度与计入等值限位后的自由度。 |
| `#branch` | 00 卷 `21621_711e1918` | Rev1 请求 0° → 45° → 90° → 45° → 0°。观察奇异区间前后的瞬时自由度。点“叠加去返 45°”让紫色去程轮廓与回程实体对照。若中途停步，仅保留最后接受的位姿。 |

## 本地构建

需要 Python 3.10+、Node.js 20+、7-Zip、Rust 和已校验的 Gallery 00、06、10 卷。
按[下载说明](README.md) 准备 `local-data/fusion360/gallery` 中的压缩包和
`volumes/inventory.json`、各装配的 `assembly.json`。从仓库根目录运行以下命令。

```sh
python -m pip install numpy playwright
npm install --prefix target/fusion360/deps --ignore-scripts --no-audit --no-fund three@0.160.1 esbuild@0.25.12 7zip-bin@5.2.0
cargo build --locked --release -p ansatz-cli
python scripts/fusion360/reliability_lab.py
python scripts/fusion360/test_reliability_lab.py
```

- 指定 `--cli` 选择一个已有的 release 可执行文件。指定 `--baseline` 可让另一版兼容的 CLI
  运行相同的往返请求，供 `#drift` 和 `#branch` 叠加比较。默认不显示这两组的基线。
  页面底部悬停版本号可查看该组 CLI 的 SHA-256。
- 指定 `--seven-zip` 选择解压程序。`--stages 1` 仅生成回程，`--stages 2` 再增加两个限位实验。
  生成器和浏览器测试均支持 `--output` 指定其他目录。测试需要本机 Chrome，会在断网状态
  逐个操作三维模型、图表和帧切换，验证窄屏布局，并保留截图。
- 默认生成 `lab/reliability.html`，在 `lab/reliability/` 保留输入 JSON、经检查的位姿和网格缓存。
  运行时不修改 `index.html`。网格、页面及其他 Gallery 派生产物仅供非商业研究，遵守
  [Fusion 360 Gallery 许可](https://github.com/AutodeskAILab/Fusion360GalleryDataset/blob/master/LICENSE.md)。

## 怎样解读结果

运动用 `ansatz-cli track --trace` 求解，逐步核对几何关系、驱动值、刚体组和已启用的限位。
静态修复用 `track --snapshot` 独立求解两次。所有显示长度均由 cm 转为 mm。
“最大原点位移”取所有实例原点相对源装配的最大距离。“回零达标”要求最大原点偏移不超过
1e−5 cm，刚体转角及转动副连续相位偏差均不超过 1e−5 rad。
“45° 去返原点差”取两次 45° 位姿间的最大原点距离。局部自由度用速度兼容矩阵独立重算，
图上空心点标记相邻采样帧之间的自由度变化。复用次数指使用已接受历史位姿作为初值且经重新求解
通过的回程步数，取自 CLI 的 `reversal_seeds`。不能单凭秩变化证明找到了正确分支。
几何通过也不保证无碰撞、满足接触或符合动力学。
四个示例仅用于复现与检查，批量成绩见[可靠性评测](reliability/README.md)。
