# URDF 生成说明

## 当前已生成文件
- `arm_from_joints.urdf`
- `sldasm_manifest.json`
- `sldasm_manifest.md`

该文件由 `front/web/joints.json` 自动生成，目标是先固定 `base -> j1 -> j2 -> j3 -> j4` 的层级与转轴，降低演示中“模型乱飞”的问题。

`sldasm_manifest.*` 由你提供的 `SLDASM + SLDPRT` 包与 `front/web/raw/*.STL` 对齐生成，用于确认零件命名与网格一一对应。

## 生成命令

```bash
node front/web/tools/build_sldasm_manifest.js
node front/web/tools/generate_urdf_from_joints.js
```

## 已做的约定
- 关节链：`base -> j1 -> j2 -> j3 -> j4`
- 关节轴：来自 `joints.json` 中 `axis`
- 关节限位：来自 `minDeg / maxDeg`（自动转为弧度）
- 网格路径：`../raw/*.STL`
- 网格单位：默认按 `mm` 导出，URDF 中统一设置 `scale="0.001 0.001 0.001"`（转为 `m`）
- 每个 link 的可视网格原点：按对应 pivot 自动做偏移（适配装配全局坐标 STL）

## 关于 SLDASM（装配约束）

本机环境未安装可用的 SolidWorks COM 或 FreeCAD 解析器，所以**无法直接在本环境中读取 SLDASM 的完整 Mate 约束**。

如果你提供以下任一方式，我可以继续把 URDF 升级为“按真实装配约束驱动”的版本：

1. SolidWorks 导出配合关系（推荐）
   - 导出每个组件的初始位姿
   - 导出配合类型（同轴、重合、距离、角度等）
   - 导出配合涉及的几何参考（孔轴/面法向/点）

2. 你提供一份中间文件（JSON/CSV）
   - 组件名
   - 父子关系
   - 关节类型（revolute/prismatic/fixed）
   - 关节轴（局部或全局）
   - 零位偏置、限位

拿到这些后，我可以继续做：
- 自动重建更准确的 link/joint 树
- 自动生成/修正 URDF
- 同步回前端 `joints.json`，减少模型层级漂移和“散架”问题
