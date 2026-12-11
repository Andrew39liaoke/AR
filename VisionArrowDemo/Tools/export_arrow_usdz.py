"""从 Arrow.blend 导出单个导航箭头为 RealityKit 可用的 USDZ。

用法（在 VisionArrowDemo 目录下）：
  /Applications/Blender.app/Contents/MacOS/Blender -b Arrow.blend \
      --python Tools/export_arrow_usdz.py -- AST-Arrow_Straight "$PWD/VisionArrowDemo/ArrowStraight.usdz"

可导出的根节点：AST-Arrow_Straight、AST-Arrow_Turn_Left、AST-Arrow_Turn_Right、AST-Arrow_Stairs、
AST-Waypoint、AST-Destination。可选参数：--only 名字前缀（逗号分隔）只导出部分网格，
--animate 导出物体动画（途经点、终点用），--squash F 把信标光柱压矮到 F 倍。App 用到的全部素材见文件末尾注释里的命令。原文件的材质是 Transparent + Emission 混合，USD 不认，
这里临时把 Principled BSDF 接到输出并接上贴图透明度，导出后 RealityKit 得到 PBR 透明材质。
导出结果为 Y 轴向上、箭头尖端朝 -Z、单位米；不会修改 Arrow.blend 本身。
"""
import bpy, sys
argv = sys.argv[sys.argv.index('--')+1:]
asset, out = argv[0], argv[1]
# --only A,B：只导出名字以这些前缀开头的网格（例如楼梯素材只取一个 V 形）；--animate：同时导出物体动画。
only = argv[argv.index('--only') + 1].split(',') if '--only' in argv else None
animate = '--animate' in argv
# --squash F：把信标竖直方向压矮到原来的 F 倍——名字含 Beam 的光柱沿高度压缩，
# 其余悬空部件（菱形、浮环）整体下移（连同位置关键帧一起平移，浮动幅度不变），底环不动、各部件粗细不变。
squash = float(argv[argv.index('--squash') + 1]) if '--squash' in argv else None
# --rest-key K：把形态键 K 设为静止形态，原来的基础形态改名为 Bend 导出成 USD blend shape（权重 0 = K，1 = Bend）。
# 箭头6 的转弯箭头基础形态是弯的，Straight 形态键是直的，Blender 里按 5 s 一圈“直→弯→直”变形；
# 导出后由 App 里的 TurnMorphSystem 按同样节奏驱动 Bend 权重。
rest_key = argv[argv.index('--rest-key') + 1] if '--rest-key' in argv else None
root = bpy.data.objects[asset]
root.location = (0, 0, 0)
parts = [o for o in root.children_recursive if o.type == 'MESH' and not o.hide_render
         and (only is None or any(o.name.startswith(prefix) for prefix in only))]


def fcurves(action):
    if action is None:
        return []
    if hasattr(action, 'fcurves') and len(action.fcurves):
        return list(action.fcurves)
    return [fc for layer in action.layers for strip in layer.strips for bag in strip.channelbags for fc in bag.fcurves]


if squash is not None:
    for o in root.children:
        if o.type != 'MESH' or o.hide_render:
            continue
        if 'Beam' in o.name:
            for v in o.data.vertices:
                v.co.z *= squash
            o.location.z *= squash
        elif o.location.z >= 0.05:
            delta = o.location.z * (squash - 1)
            o.location.z += delta
            action = o.animation_data.action if o.animation_data else None
            for fc in fcurves(action):
                if fc.data_path == 'location' and fc.array_index == 2:
                    for key in fc.keyframe_points:
                        key.co.y += delta
                        key.handle_left.y += delta
                        key.handle_right.y += delta
        print('SQUASH', o.name, round(o.location.z, 3))
if rest_key is not None:
    for o in parts:
        keys = o.data.shape_keys
        if keys is None or rest_key not in keys.key_blocks:
            continue
        basis, rest = keys.key_blocks[0], keys.key_blocks[rest_key]
        bent = [v.co.copy() for v in basis.data]
        straight = [v.co.copy() for v in rest.data]
        for i, v in enumerate(o.data.vertices):
            v.co = straight[i]
            basis.data[i].co = straight[i]
            rest.data[i].co = bent[i]
        rest.name = 'Bend'
        rest.value = 0.0
        keys.animation_data_clear()
        print('REST', o.name, rest_key, '-> Bend blend shape')
opacity_fixes = {}
for o in parts:
    for slot in o.material_slots:
        m = slot.material
        nt = m.node_tree
        bsdf = nt.nodes.get('Principled BSDF'); outn = nt.nodes.get('Material Output')
        tex = next((n for n in nt.nodes if n.type == 'TEX_IMAGE'), None)
        was_used = bool(bsdf.outputs['BSDF'].links)
        math = next((n for n in nt.nodes if n.type == 'MATH'), None)
        if math: print('MATH', m.name, math.operation, [round(i.default_value,3) for i in math.inputs if not i.is_linked])
        # USD Preview Surface 只认 Principled BSDF 直接接到输出、贴图直接接到输入的情况。
        nt.links.new(bsdf.outputs['BSDF'], outn.inputs['Surface'])
        if tex and not bsdf.inputs['Alpha'].is_linked:
            nt.links.new(tex.outputs['Alpha'], bsdf.inputs['Alpha'])
        emit = next((n for n in nt.nodes if n.type == 'EMISSION'), None)
        if emit and not bsdf.inputs['Emission Color'].is_linked and not emit.inputs['Color'].is_linked:
            bsdf.inputs['Emission Color'].default_value = emit.inputs['Color'].default_value
        if emit:
            bsdf.inputs['Emission Strength'].default_value = emit.inputs['Strength'].default_value
        # 纯发光材质（箭头6 转弯箭头）：Principled 原本没接，底色改成发光色，否则导出后是浅灰色受光面。
        if emit and not tex and not bsdf.inputs['Base Color'].is_linked and not was_used:
            bsdf.inputs['Base Color'].default_value = emit.inputs['Color'].default_value
        # Transparent + Emission 的 Mix Shader（柔光层）：混合系数就是不透明度。
        mix = next((n for n in nt.nodes if n.type == 'MIX_SHADER'), None)
        if mix and not tex and not bsdf.inputs['Alpha'].is_linked and not mix.inputs[0].is_linked:
            second = mix.inputs[2].links[0].from_node.type if mix.inputs[2].is_linked else None
            factor = mix.inputs[0].default_value
            bsdf.inputs['Alpha'].default_value = factor if second == 'EMISSION' else 1 - factor
            # Blender 的 USD 导出器不写未连接贴图的 Alpha（总是 opacity = 1），导出后再用 pxr 补上。
            opacity_fixes[m.name.replace('-', '_').replace('.', '_')] = bsdf.inputs['Alpha'].default_value
        # USD Preview Surface 没有透射，玻璃改用更低的不透明度近似。
        if bsdf.inputs['Transmission Weight'].default_value >= 0.5 and not bsdf.inputs['Alpha'].is_linked:
            bsdf.inputs['Alpha'].default_value *= 0.6
        bsdf.inputs['Transmission Weight'].default_value = 0.0
        print('MAT', o.name, m.name, 'alpha', bsdf.inputs['Alpha'].is_linked, round(bsdf.inputs['Alpha'].default_value, 3), 'mix', mix and [l.from_node.type for i in mix.inputs[1:] for l in i.links], 'emit', bsdf.inputs['Emission Strength'].default_value)
bpy.ops.object.select_all(action='DESELECT')
root.select_set(True)
for o in parts: o.select_set(True)
bpy.context.view_layer.objects.active = root
bpy.ops.wm.usd_export(filepath=out, selected_objects_only=True, export_animation=animate,
    export_materials=True, generate_preview_surface=True, export_textures_mode='NEW', overwrite_textures=True,
    convert_orientation=True, export_global_forward_selection='NEGATIVE_Z', export_global_up_selection='Y',
    export_lights=False, export_cameras=False, export_custom_properties=False, triangulate_meshes=True,
    export_shapekeys=rest_key is not None, export_armatures=False,
    root_prim_path='/root', convert_world_material=False)
if opacity_fixes:
    import os, tempfile
    from pxr import Usd, UsdShade, UsdUtils
    stage = Usd.Stage.Open(out)
    for prim in stage.Traverse():
        if prim.IsA(UsdShade.Material) and prim.GetName() in opacity_fixes:
            for child in prim.GetChildren():
                shader = UsdShade.Shader(child)
                if shader and shader.GetIdAttr().Get() == 'UsdPreviewSurface':
                    shader.GetInput('opacity').Set(opacity_fixes[prim.GetName()])
                    print('OPACITY', prim.GetName(), round(opacity_fixes[prim.GetName()], 3))
    flat = os.path.join(tempfile.mkdtemp(), os.path.splitext(os.path.basename(out))[0] + '.usdc')
    stage.Export(flat)
    del stage
    os.remove(out)
    UsdUtils.CreateNewUsdzPackage(flat, out)
print('EXPORTED', out)
# 注意：新版转弯箭头来自 Arrow6.blend（设计稿“箭头6”），不是 Arrow.blend。

# App 用到的素材（在 VisionArrowDemo 目录下逐条执行）：
#   B=/Applications/Blender.app/Contents/MacOS/Blender; O="$PWD/VisionArrowDemo"
#   $B -b Arrow.blend --python Tools/export_arrow_usdz.py -- AST-Arrow_Straight   "$O/ArrowStraight.usdz"
#   转弯箭头（平面纯色箭头 + 3 层柔光，直→弯变形）：
#   $B -b Arrow6.blend --python Tools/export_arrow_usdz.py -- AST-Arrow_Turn_Left  "$O/ArrowTurnLeft.usdz"  --only GEO-Turn_Left_Arrow  --rest-key Straight
#   $B -b Arrow6.blend --python Tools/export_arrow_usdz.py -- AST-Arrow_Turn_Right "$O/ArrowTurnRight.usdz" --only GEO-Turn_Right_Arrow --rest-key Straight
#   （旧版立体转弯箭头：-- AST-Arrow_Turn_Left/Right，源文件 Arrow.blend，不加 --only / --rest-key）
#   $B -b Arrow.blend --python Tools/export_arrow_usdz.py -- AST-Arrow_Stairs     "$O/ArrowStairChevron.usdz" --only GEO-StairChevron_01
#   （路点标记已改用设计稿 MarkerChevron.usdz（原 JT.usdz，直接放进工程，不从 Arrow.blend 导出）；
#    如需恢复光柱信标：-- AST-Waypoint "$O/MarkerWaypoint.usdz" --animate --squash 0.7）
#   $B -b Arrow.blend --python Tools/export_arrow_usdz.py -- AST-Destination      "$O/MarkerDestination.usdz" --animate
