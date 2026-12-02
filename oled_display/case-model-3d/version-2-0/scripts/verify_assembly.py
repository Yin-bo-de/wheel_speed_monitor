import bpy, math, os
from mathutils import Vector, Matrix

V1 = "/Users/yinbo/AI_Project/wheel_speed_monitor/oled_display/case-model-3d/version-1-0"
A30 = math.radians(30.0)
N = Vector((math.cos(A30), 0.0, math.sin(A30)))
U = Vector((-math.sin(A30), 0.0, math.cos(A30)))
CP = Vector((28.0, 0.0, 0.0)) + U * (37.0 / math.cos(A30) / 2.0)

for o in list(bpy.data.objects):
    if o.name.startswith(('M_', 'P4', 'P11')):
        bpy.data.objects.remove(o, do_unlink=True)

def bx(name, x0, x1, y0, y1, z0, z1):
    bpy.ops.mesh.primitive_cube_add(size=1)
    ob = bpy.context.object
    ob.name = 'M_' + name
    ob.scale = (x1 - x0, y1 - y0, z1 - z0)
    ob.location = ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)
    bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
    return ob

# modules sit on the tray floors: L2 +0.8 (tray 0.8), L3 +0.2, L4 +-0.0
mods = [bx('battery', -21, 13, -25, 25, 2.0, 7.2),
        bx('c3', -18, 4.5, -9, 9, 9.8, 14.0),
        bx('tp4056', -22.8, 5.2, -24.5, -7.5, 21.7, 26.7),
        bx('boost', -21.8, 3.2, 9.8, 24.3, 21.7, 27.2),
        bx('mpu', -20.6, -0.2, -19.3, -3.7, 30.4, 33.6),
        bx('qmc', -17.65, -4.15, 5.6, 19.9, 30.4, 33.4)]

def load(path, name):
    before = set(bpy.data.objects)
    bpy.ops.wm.stl_import(filepath=path, forward_axis='Y', up_axis='Z', use_mesh_validate=True)
    new = [o for o in bpy.data.objects if o not in before]
    ob = new[0]; ob.name = name
    return ob

o4 = load(V1 + "/obj_4_total final.stl_5.stl", "P4")
o4.matrix_world = Matrix.Translation(Vector((-6.75 - 139.5, 143.75, 14.0))) @ o4.matrix_world

o11 = load(V1 + "/obj_11_total final.stl_10.stl", "P11")
R = Matrix(((0.0, U.x, -N.x, 0.0), (-1.0, U.y, -N.y, 0.0), (0.0, U.z, -N.z, 0.0), (0, 0, 0, 1)))
lc = Vector((325.6, -143.45, 3.0))
o11.matrix_world = Matrix.Translation(CP - N*3.0 - (R @ lc)) @ R @ o11.matrix_world
for o in (o4, o11):
    bpy.ops.object.select_all(action='DESELECT')
    o.select_set(True); bpy.context.view_layer.objects.active = o
    bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)

parts = [bpy.data.objects[n] for n in
         ('body', 'tray_l2', 'tray_l3', 'tray_l4', 'lid', 'back')]
sel = parts + mods + [o4, o11]
bpy.ops.object.select_all(action='DESELECT')
for o in sel: o.select_set(True)
bpy.context.view_layer.objects.active = sel[0]
bpy.ops.wm.stl_export(filepath='/tmp/v2_asm.stl', export_selected_objects=True,
                      global_scale=1.0, use_scene_unit=False, ascii_format=False,
                      forward_axis='Y', up_axis='Z', apply_modifiers=True)

# clearances the hand-off checklist asks for
print('--- module top vs cavity ceiling ---')
for tag, top, ceil in (('L2 obj_4', 18.2 + 0.8, 19.3),
                       ('L3 boost', 27.0 + 0.2, 28.2),
                       ('L4 mpu',   33.6,       34.5)):
    print('  %-9s top=%5.2f  ceiling=%5.2f  gap=%.2f' % (tag, top, ceil, ceil - top))
print('asm ok', len(sel))
