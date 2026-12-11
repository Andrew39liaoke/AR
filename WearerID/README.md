# WearerID（Apple Vision Pro · 根据手部特征和身高识别佩戴者）

独立验证工程：只靠手部骨骼特征和设备离地高度，能不能认出是谁。
设计文档：[Docs/用户自动识别_设计.md](Docs/用户自动识别_设计.md)

当前进度：**P2 完成**（还没在真机上跑过完整流程）。
- P0：工程骨架、Core 包里的数据模型、特征提取、匹配与判定，以及合成数据单元测试。
- P1：沉浸空间里的采集（身高 + 双手）、调试骨架、本机数据库和原始帧、导出。
- P2：识别流程（识别 / 不确定 / 没认出来 → 确认或纠正）、用户管理（改名、合并、删除）、识别记录与统计、阈值设置。

## 目录结构

- `WearerID/`：visionOS App
  - `App/`：入口、全局状态（识别流程、确认与纠正）、存储位置与导出
  - `Capture/`：ARKit 采集会话、原始帧转换、调试骨架
  - `UI/`：主窗口、用户详情、识别记录、阈值设置；沉浸空间的提示面板和识别结果卡片
- `Packages/WearerIDCore/`：纯 Swift，可在 macOS 上测试
  - `HandSkeleton`：27 个关节、24 段骨头、尺寸特征的定义
  - `CaptureModels`：原始帧（手部、头部）与一次采集的数据，可编码成 JSON
  - `Features`：特征定义；扁平化成匹配用的 `FeatureKey`
  - `FeatureExtractor`：有效帧筛选、身高测量、手部特征、采集结束条件
  - `Matcher`：模板、σ 估计、距离、开集判定
  - `IdentityStore`：GRDB 数据库（用户、样本、识别记录）+ 原始帧文件 + 导出
  - `Recognition`：识别入库、确认、合并用户、统计
- `Docs/`：设计文档
- `Data/`：导出的实验数据（含生物特征，不提交）

## 构建与测试

运行 Core 的单元测试（macOS）：

```bash
swift test --package-path Packages/WearerIDCore
```

用 Xcode 打开 `WearerID.xcodeproj`，选择 Apple Vision Pro 真机运行。手部追踪在模拟器里没有数据。
App 的源码目录是 Xcode 的同步文件夹，在 `WearerID/` 下新建的 `.swift` 文件会自动加入 target。
