import bpy
from mathutils import Vector

OUT = "/Users/yinbo/AI_Project/wheel_speed_monitor/oled_display/case-model-3d/version-2-0"
sc = bpy.context.scene

# every part is modelled in world space; the exploded views below only move
# object locations, so reset them first
for o in bpy.data.objects:
    if o.type == 'MESH':
        o.location = (0.0, 0.0, 0.0)

COL = {'body': (0.82, 0.84, 0.87), 'lid': (0.55, 0.67, 0.82), 'back': (0.55, 0.67, 0.82),
       'tray_l2': (0.95, 0.72, 0.40), 'tray_l3': (0.55, 0.80, 0.55), 'tray_l4': (0.88, 0.55, 0.55)}


def mat(name, rgb, rough=0.55):
    m = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    bsdf = next((n for n in nt.nodes if n.type == 'BSDF_PRINCIPLED'), None)
    if bsdf is None:
        bsdf = nt.nodes.new('ShaderNodeBsdfPrincipled')
        out = next((n for n in nt.nodes if n.type == 'OUTPUT_MATERIAL'), None) \
            or nt.nodes.new('ShaderNodeOutputMaterial')
        nt.links.new(bsdf.outputs[0], out.inputs[0])
    bsdf.inputs['Base Color'].default_value = (rgb[0], rgb[1], rgb[2], 1)
    bsdf.inputs['Roughness'].default_value = rough
    m.diffuse_color = (rgb[0], rgb[1], rgb[2], 1)
    return m


for o in bpy.data.objects:
    if o.type != 'MESH':
        continue
    o.data.materials.clear()
    o.data.materials.append(mat('mat_' + o.name, COL.get(o.name, (0.35, 0.36, 0.40))))

sc.render.engine = 'BLENDER_WORKBENCH'
sc.display.shading.light = 'STUDIO'
sc.display.shading.color_type = 'MATERIAL'
sc.display.shading.show_cavity = True
sc.render.resolution_x, sc.render.resolution_y = 1700, 1300
sc.render.resolution_percentage = 100
sc.render.film_transparent = False

cam = bpy.data.objects.get('Cam')
if cam is None:
    cam = bpy.data.objects.new('Cam', bpy.data.cameras.new('Cam'))
    bpy.context.collection.objects.link(cam)
cam.data.type = 'ORTHO'
sc.camera = cam


def shoot(path, center, direction, scale):
    cam.data.ortho_scale = scale
    d = Vector(direction).normalized()
    cam.location = Vector(center) + d * 250.0
    cam.rotation_euler = (-d).to_track_quat('-Z', 'Y').to_euler()
    sc.render.filepath = path
    bpy.ops.render.render(write_still=True)
    print('saved', path)


def only(names):
    for o in bpy.data.objects:
        if o.type == 'MESH':
            o.hide_render = o.name not in names


ALL = [o.name for o in bpy.data.objects if o.type == 'MESH']

# 1) closed assembly
only(ALL)
shoot(OUT + '/v3_preview_closed.png', (1, 0, 11), (0.85, 0.75, 0.42), 110.0)

# 2) exploded: trays pulled straight back, lid / back removed
PULL = {'tray_l2': 16.0, 'tray_l3': 26.0, 'tray_l4': 36.0,
        'M_c3': 16.0, 'P4': 16.0, 'M_tp4056': 26.0, 'M_boost': 26.0,
        'M_mpu': 36.0, 'M_qmc': 36.0}
for n, dx in PULL.items():
    bpy.data.objects[n].location.x -= dx
only([n for n in ALL if n not in ('lid', 'back')])
shoot(OUT + '/v3_preview_side.png', (-16, 0, 12), (0.05, -1.0, 0.18), 95.0)
only(['tray_l2', 'tray_l3', 'tray_l4'])
shoot(OUT + '/v3_preview_trays.png', (-14, -2, 12), (-0.85, -0.60, 0.45), 110.0)

# 3) each tray on its own
for tgt in ('tray_l2', 'tray_l3', 'tray_l4'):
    only([tgt])
    ob = bpy.data.objects[tgt]
    bb = [ob.matrix_world @ Vector(c) for c in ob.bound_box]
    ctr = Vector(((min(p.x for p in bb) + max(p.x for p in bb)) / 2,
                  (min(p.y for p in bb) + max(p.y for p in bb)) / 2,
                  (min(p.z for p in bb) + max(p.z for p in bb)) / 2))
    shoot(OUT + '/v3_%s.png' % tgt, ctr, (-0.80, -0.62, 0.62), 72.0)

# 4) lid pry slot close-up: rear top, everything back in place
for o in bpy.data.objects:
    if o.type == 'MESH':
        o.location = (0.0, 0.0, 0.0)
only(ALL)
shoot(OUT + '/v3_preview_pry.png', (-21.6, 0.0, 35.6), (-0.58, 0.26, 0.77), 24.0)

# 5) back-cover pry notch close-up: top centre of the back plate
shoot(OUT + '/v3_preview_pry_back.png', (-24.6, 0.0, 34.9), (-0.60, 0.32, 0.73), 18.0)
only(ALL)
