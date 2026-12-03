# 自定义视觉资产预留目录

- **独立 `.usdz` 模型**：可直接放入本目录并拖入 Xcode Target 的 `Copy Bundle Resources`，然后在自定义 `NavigationVisualAssetProvider` 中加载。
- **Reality Composer Pro 场景 / ShaderGraph / Timeline / 粒子**：建议直接打开 `Packages/RealityKitContent/Package.realitycomposerpro`，编辑 `Prefabs/FlatArrow.usda` 与 `Prefabs/ArrivalEffect.usda`。

## 朝向与尺度约定
- 箭头尖端指向 **`-Z`**，上方为 **`+Y`**，平地模型 Pivot 位于底部中心 `(0, 0, 0)`，单位严格为 **米（1 unit = 1 m）**。
