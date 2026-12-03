# NursingHomeNav（Apple Vision Pro · visionOS 27 养老院跨楼层自主导航）

面向 **visionOS 27+** 的全新独立空间导航工程（当前已完成 **阶段 M1：单层自动建图、原生 3D NavMesh 烘焙、随机选点寻路与安全渲染闭环**）。

关联总设计文档：[VisionPro_visionOS27_养老院跨楼层自主导航_技术实现方案.md](../VisionPro_visionOS27_%E5%85%BB%E8%80%81%E9%99%A2%E8%B7%A8%E6%A5%BC%E5%B1%82%E8%87%AA%E4%B8%BB%E5%AF%BC%E8%88%AA_%E6%8A%80%E6%9C%AF%E5%AE%9E%E7%8E%B0%E6%96%B9%E6%A1%88.md)

## 运行环境要求
- **Xcode 27.2+**（含 `visionOS 27.2 SDK`）
- **Apple Vision Pro（visionOS 27+）真机**（世界追踪与场景重建不可在模拟器完整运行）
- Bundle ID：`com.lixinyao.NursingHomeNav` · 自动签名 Team：`4NR3W5RJJ9`

## 目录结构
- `NursingHomeNav/`：visionOS 27 主应用源码（`App` / `Sensing` / `Mapping` / `Navigation` / `Rendering` / `UI`）
- `Packages/NursingHomeNavCore/`：纯 Swift 6 空间清洗、地面投影、随机采样与路径后处理包（支持 Mac 端 `swift test`）
- `Packages/RealityKitContent/`：Reality Composer Pro（`.rkassets`）专属资产包，预留 `Prefabs/FlatArrow.usda` 与 `Prefabs/ArrivalEffect.usda` 供自定义视觉特效

## 打开与测试
1. 使用 **Xcode 27.2** 打开 `NursingHomeNav.xcodeproj`，选择已连接的 Apple Vision Pro 真机运行（`Cmd + R`）。
2. 如需修改自定义箭头/到着特效，在 Xcode 中展开 `Packages/RealityKitContent`，点击 `Package.realitycomposerpro` → **Open in Reality Composer Pro**，或在 `NursingHomeNav/Rendering/CustomVisuals/` 替换 `NavigationVisualAssetProvider` 实现。
3. 运行离线单元测试：
   ```bash
   DEVELOPER_DIR=/Applications/Xcode.app/Contents/Developer swift test --package-path Packages/NursingHomeNavCore
   ```
