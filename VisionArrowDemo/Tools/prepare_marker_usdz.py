"""把设计稿路点标记（箭头.usdz，内部名 MARKER_Point_Chevron）整理成 App 用的 VisionArrowDemo/MarkerChevron.usdz。

设计稿文件标成 upAxis = Z，但模型实际按 Y 轴向上搭建（V 形在 y = 0.64–1.0 m，光环在 XZ 平面）。
RealityKit 按 Z 轴向上加载会把整个标记放倒；之前的做法是把 ASSET_MARKER_Chevron 从根节点摘下来，
但这样会丢掉挂在根节点上的烘焙动画（V 形上下浮动、光环缩放脉冲）。这里直接把 upAxis 改成 Y 再重新打包，
模型、贴图、动画都不动。

用法（在 VisionArrowDemo 目录下）：
  /Applications/Blender.app/Contents/MacOS/Blender -b --python Tools/prepare_marker_usdz.py -- \
      箭头.usdz "$PWD/VisionArrowDemo/MarkerChevron.usdz"
"""
import os, sys, tempfile, zipfile
from pxr import Sdf, Usd, UsdGeom, UsdUtils

argv = sys.argv[sys.argv.index('--') + 1:]
source, out = argv[0], argv[1]
work = tempfile.mkdtemp()
with zipfile.ZipFile(source) as archive:
    archive.extractall(work)
    root_layer = next(n for n in archive.namelist() if n.endswith(('.usdc', '.usda')))
path = os.path.join(work, root_layer)
stage = Usd.Stage.Open(path)
print('UP AXIS', UsdGeom.GetStageUpAxis(stage), '-> Y')
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
stage.GetRootLayer().Save()
del stage
if os.path.exists(out):
    os.remove(out)
UsdUtils.CreateNewUsdzPackage(path, out)
print('PACKAGED', out)
