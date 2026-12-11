"""把路点标记 MarkerChevron.usdz 的地面光环贴图（T_Ring_RadialBlue.png）透明度按倍数提高，重新打包 usdz。

App 里光环改成不受光照的 UnlitMaterial（避免透明处反光显出灰色方板）后，没有了原来 PBR 的发光叠加，
贴图透明度最高只有约 0.51，真机上浅色地面几乎看不到，所以把贴图透明度整体放大（超过 1 的截断）；
可选第 4 个参数把颜色向青白色 (0.6, 0.95, 1.0) 提亮（0 = 原色，1 = 全部变成青白）：纯蓝亮度低，白天对比不够。
始终从未修改的原件 MarkerChevron_original.usdz 生成，倍数可重复调整。

用法（在 VisionArrowDemo 目录下）：
  /Applications/Blender.app/Contents/MacOS/Blender -b --python Tools/brighten_marker_ring.py -- \
      MarkerChevron_original.usdz "$PWD/VisionArrowDemo/MarkerChevron.usdz" 1.8 0
"""
import bpy, os, sys, tempfile, zipfile
from pxr import UsdUtils

argv = sys.argv[sys.argv.index('--') + 1:]
source, out, gain = argv[0], argv[1], float(argv[2])
lift = float(argv[3]) if len(argv) > 3 else 0.0
target = (0.6, 0.95, 1.0)
work = tempfile.mkdtemp()
with zipfile.ZipFile(source) as archive:
    archive.extractall(work)
    root_layer = next(n for n in archive.namelist() if n.endswith(('.usdc', '.usda')))
path = os.path.join(work, 'textures', 'T_Ring_RadialBlue.png')
image = bpy.data.images.load(path)
image.alpha_mode = 'STRAIGHT'
pixels = list(image.pixels)
peak = 0.0
for i in range(0, len(pixels), 4):
    for c in range(3):
        pixels[i + c] += (target[c] - pixels[i + c]) * lift
    pixels[i + 3] = min(1.0, pixels[i + 3] * gain)
    peak = max(peak, pixels[i + 3])
image.pixels = pixels
image.filepath_raw = path
image.file_format = 'PNG'
image.save()
print('RING alpha gain', gain, 'color lift', lift, 'peak', round(peak, 3))
if os.path.exists(out):
    os.remove(out)
UsdUtils.CreateNewUsdzPackage(os.path.join(work, root_layer), out)
print('PACKAGED', out)
