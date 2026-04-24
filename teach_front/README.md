# teach_front（教学展示前端）

`teach_front` 现在已切换为 **Demo1 URDF 驱动建模**，并与 `front` 共用同一套模型重建流程。

## 当前状态

- 机械臂模型来源：`Demo1/urdf/Try.SLDASM.urdf`
- 网格来源：`Demo1/meshes/*.STL`
- 运行网格：`teach_front/web/models/raw/demo1_global_*.STL`（由脚本自动生成）
- 运行配置：`teach_front/web/joints.json`（由脚本自动重建）

## 一键重建（推荐）

在工作区根目录执行：

```bash
node front/web/tools/rebuild_model_from_demo1.js
```

该命令会同时更新：

1. `front/web/joints.json`
2. `teach_front/web/joints.json`
3. `front/web/raw/demo1_global_*.STL`
4. `teach_front/web/models/raw/demo1_global_*.STL`
5. `front/web/urdf/demo1_model.json`

## 启动 teach_front

```powershell
python -m http.server 8091 --bind 0.0.0.0 --directory "d:\04_projects\STM32\teach_front"
```

访问：

```text
http://<你的IP>:8091/web/index.html?force=demo1
```

## 说明

- `teach_front` 里关节的 `parent`、`pivot`、`axis` 均来自 Demo1 模型重建结果。
- 若你更新了新的 URDF/CSV/mesh，只需替换 `Demo1` 内容并重跑重建脚本。
