"""Collect only verified deliverables. Paths are relative to the dataset root."""
from hashlib import sha256
import json
from pathlib import Path
import shutil

from build import ROOT, OUTPUT, write

BASE = 'https://www.modelscope.cn/datasets/hikane6/ansatz-assembly/resolve/master/'
GROUPS = {'screw': '进给与定位', 'planar': '平面连杆', 'machines': '齿轮与机械臂', 'spatial': '空间闭环'}


def read(path):
    return json.loads(path.read_text(encoding='utf8'))


def file_info(p):
    return dict(path=p.relative_to(OUTPUT).as_posix(), bytes=p.stat().st_size,
                sha256=sha256(p.read_bytes()).hexdigest())


def item(path):
    slug = path.name
    files = dict(cad=slug+'.dcprt', step=slug+'.step', preview='preview.png',
                 tracking='tracking.json', metadata='demo.json', validation='validation.json')
    if {f.name for f in path.iterdir()} != set(files.values()):
        raise ValueError(f'{slug}: missing or unexpected files')
    demo, motion, evidence = [read(path / files[k]) for k in ('metadata','tracking','validation')]
    cad = read(ROOT/'target/assembly-preview'/(slug+'.cad-result'))
    model = motion['model']
    assert demo['id'] == evidence['id'] == slug
    assert len(demo['parts']) == cad['instances'] == cad['stepLeaves'] == len(model['entities'])
    assert [d['cli'] for d in demo['drives']] == [r['drive'] for r in evidence['results']]
    assert evidence['frames'] > 0 and evidence['maxResidual'] < 1e-6
    for test in evidence['results']:
        assert test['dof'] == cad['dof'] and test['steps'] > 0
        assert test['returnMm'] < 1e-6 and test['returnRad'] < 1e-6
    return dict(id=slug, title=demo['title'], description=demo['description'], group=demo['group'],
                parts=len(model['entities']), constraints=len(model['constraints']),
                kinds=sorted({c['kind']['type'] for c in model['constraints']}),
                dof=cad['dof'], drives=demo['drives'], frames=evidence['frames'],
                triangles=cad['triangles'], files={key:file_info(path/name) for key,name in files.items()})


def card(catalog):
    items = catalog['items']
    version = catalog['solver'].split('@')[1]
    lines = ['---', 'license: Apache License 2.0', '---', '# Ansatz Assembly · 可求解三维装配体', '',
             f'20 个原创参数化装配示例，面向 dsh-cad 的 CAD 空间和 Ansatz {version}。'
             '按名称选择模型，点 **CAD** 下载后直接导入工作空间。'
             '需要在其他 CAD 中继续建模时可单独下载 STEP。', '',
             f'![装配体总览]({BASE}overview.png)', '',
             f'**[机器可读索引]({BASE}index.json)** · '
             f'[Node.js 下载及校验示例]({BASE}download.mjs) · '
             f'[求解器与接口说明](https://github.com/LAU-MARS/Ansatz/tree/v{version})', '',
             '## 选一个装配体', '',
             '| 装配 | 刚体 | 自由度 | 运动 | 文件 |', '|---|---:|---:|---|---|']
    for d in items:
        links = ' · '.join(f"[{label}]({BASE}{d['files'][key]['path']})"
                           for key,label in [('cad','CAD'),('step','STEP'),('tracking','求解'),('preview','图')])
        lines.append(f"| {d['title']} | {d['parts']} | {d['dof']} | {d['description']} | {links} |")
    lines += ['', '## 在 dsh-cad 中加载', '',
              '1. 从根目录读取 `index.json`。列表显示 `title`、`description`，缩略图用 `files.preview`。'
              '文件 URL 为 `baseUrl + file.path`，下载后检查 `bytes` 和 `sha256`。建议以哈希为缓存键。',
              '2. 点击加载时仅取 `files.cad`。这是自包含的 `.dcprt`，含建模历史、装配实例和约束。'
              '在 dsh-cad 0.18.0 的独立建模进程中逐项重放并核对了装配树。'
              'STEP 提供命名实体与放置关系，运动约束保存在 CAD 文档和独立 JSON 中。',
              f'3. 播放时取 `files.tracking` 和 `files.metadata`。使用 `ansatz-wasm@{version}` 的 '
              '`new MotionSession(tracking)`，根据 `drives[i].named` 选择 '
              '`driveCoordinate(joint_id, coordinate, value)` 或 `drive(joint_id, value)`。'
              '检查 `ok` 与 `result.reached`，使用 `result.report.entities` 的最后合法位姿。'
              '将刚体 ID 通过 `demo.json` 中的 `parts[].id → instance` 映射回 CAD 实例。'
              '可用 dsh-cad 的 `rigid3ToInstance` 转换角度。结束后调用 `free()`。', '',
              '### 快速体验', '', '使用 Node.js 20 或更高版本。下载一个模型只需 Node.js，无需运行 Python 或安装求解器。', '',
              '```sh', f'curl -fL {BASE}download.mjs -o download.mjs',
              'node download.mjs --list', 'node download.mjs dual-rssr',
              'node download.mjs screw-clamp --step', f'npm install ansatz-wasm@{version} --registry=https://registry.npmjs.org/',
              'node download.mjs six-bar --solve', '```', '',
              '默认保存到 `./ansatz-assembly/<id>/`，包括 .dcprt、tracking.json 和 demo.json。'
              '可加 `--step` 或 `--preview`，已有且校验通过的文件直接复用。', '',
              '## 验证范围', '',
              f"共 {sum(d['parts'] for d in items)} 个刚体、{sum(len(d['drives']) for d in items)} 个独立驱动测试。"
              f"在官方 npm 包与本地原生 CLI 之间对照了 {sum(d['frames'] for d in items):,} 个已接受子步。"
              '各驱动分别从初始位姿到上界、下界，再回零。'
              '每个目录的 `validation.json` 给出步数、移动刚体、最大残差及回程误差。'
              '长度单位 mm，角度 rad，Z 向上。自由度是未驱动零位的局部数值，球铰连杆可保留绕自身轴线的自由转动。', '',
              '给定范围是独立驱动的测试行程，未穷举多输入组合。几何为教学与集成简化模型，'
              '例如螺纹由导程约束表达，齿轮用离散齿形与传动比。未验证全行程碰撞、接触力、动力学或制造公差。'
              '没有打包 Fusion 360 Gallery 文件。', '',
              '## 来源与许可', '',
              '数据集沿用 Apache License 2.0。四个空间闭环采用 Ansatz 的原创参数化参考机构，'
              f'坐标转换为 Z 向上、毫米制。保留 [Ansatz 的 MIT 许可]({BASE}NOTICE.txt)。', '']
    return '\n'.join(lines)


if __name__ == '__main__':
    items = [item(d) for d in sorted((OUTPUT/'demos').iterdir())]
    if len(items) != 20:
        raise ValueError('Expected the complete set of 20 demos')
    versions = {read(p/'validation.json')['version'] for p in (OUTPUT/'demos').iterdir()}
    if len(versions) != 1:
        raise ValueError('All 20 validations must use the same solver version')
    c = dict(schemaVersion=1, solver='ansatz-wasm@' + versions.pop(), baseUrl=BASE, units='mm',
             upAxis='Z', angle='rad', groups=GROUPS, items=items)
    write(OUTPUT/'index.json', c)
    (OUTPUT/'README.md').write_text(card(c), encoding='utf8', newline='\n')
    shutil.copyfile(ROOT/'LICENSE', OUTPUT/'NOTICE.txt')
    shutil.copyfile(Path(__file__).with_name('download.mjs'), OUTPUT/'download.mjs')
    print('Catalog ready', len(items), 'demos')
