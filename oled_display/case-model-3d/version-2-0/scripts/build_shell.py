exec(open('/Users/yinbo/AI_Project/wheel_speed_monitor/oled_display/case-model-3d/version-2-0/scripts/lib.py').read())

wipe()

def cyly(name, xc, y, z, half, r, seg=24):
    """cylinder along X"""
    c = cyl(name, 0.0, 0.0, -half, half, r, seg)
    c.matrix_world = Matrix.Translation((xc, y, z)) @ Matrix.Rotation(math.radians(90), 4, 'Y')
    return c

# ---------------------------------------------------------------- 1. outer body
body = box('body', BX0, BX1, -BY, BY, 0.0, BZ1)
boolean(body, xform_box('frontcut', 700, 700, 700, R_CUT, P0 + N*350))

# appearance chamfer (0.8 x 45 deg) -- applied at the very end, see section 12
CH = 1.0
K  = CH / math.sqrt(2.0)

def cut_plane(name, n, p):
    n = Vector(n).normalized()
    d = n.dot(Vector(p))
    rot = n.to_track_quat('X', 'Z').to_matrix().to_4x4()
    return xform_box(name, 300, 300, 300, rot, n * (d + 150.0))

def chamfer(n1, n2, p):
    n = (Vector(n1) + Vector(n2)).normalized()
    boolean(body, cut_plane('ch', n, Vector(p) - n * K))

# ---------------------------------------------------------------- 2. layer cavities
# the top layer runs straight up into the lid pocket (single cut: no coplanar seam)
LAYERS = [L_BAT, L_C3, L_PWR, (L_SEN[0], BZ1 + 6)]
for i, (z0, z1) in enumerate(LAYERS):
    cav = box('cav%d' % i, INX, BX1 + 6, -INY, INY, z0, z1)
    boolean(cav, xform_box('fin%d' % i, 700, 700, 700, R_CUT, P0_IN + N*350))
    boolean(body, cav)
chk(body, 'layers')

# ---------------------------------------------------------------- 3. screen pocket (snug to obj_11) + pry slots
boolean(body, panel_box('screen', 0, 0, 2.45, 30.70, 30.30, 6.9))
boolean(body, panel_box('pry_up',  16.30, 0, 2.25, 2.20, 10.0, 6.5))
boolean(body, panel_box('pry_dn', -16.30, 0, 2.25, 2.20, 10.0, 6.5))
boolean(body, panel_box('cslot', 0, 0, 6.6, 4.0, 14.0, 3.2))
chk(body, 'screen')

# ---------------------------------------------------------------- 4. open back + cover seat (one cutter)
bw = box('backwin', BX0 - 1, -22.0, -26.0, 26.0, L_BAT[0], LID_BOTTOM)
boolean(bw, box('seat', BX0 - 1, BX0 + 2.0, -27.4, 27.4, 0.8, 35.7), 'UNION')
boolean(body, bw)
chk(body, 'back cut')

# ---------------------------------------------------------------- 6. corner screw posts (top lid, M2)
POSTS = [(-18.0, -25.5), (-18.0, 25.5), (-6.0, -25.5), (-6.0, 25.5)]
for (px, py) in POSTS:
    boolean(body, cyl('post', px, py, L_SEN[0], LID_BOTTOM, 4.0), 'UNION')

# ---------------------------------------------------------------- 7. wall wire grooves
for sy in (-1, 1):
    y0, y1 = (INY, BY - 1.0) if sy > 0 else (-BY + 1.0, -INY)
    cut(body, 'groove', -15.5, -7.5, y0, y1, L_BAT[0], LID_BOTTOM - 0.6)
chk(body, 'posts+grove')

# ---------------------------------------------------------------- 8. back-cover screw blocks (4x M2, horizontal)
for sy in (-1, 1):
    for (z0, z1) in ((7.6, 10.6), (28.2, 31.2)):
        add(body, 'bblock', -23.0, -19.0, min(19.0, 19.0*sy) if sy > 0 else -27.0,
            27.0 if sy > 0 else -19.0, z0, z1)
for sy in (-1, 1):
    boolean(body, cyly('bscrew', -23.25, 24.0*sy, 8.3, 3.75, 0.85))
    boolean(body, cyly('bscrew', -23.25, 24.0*sy, 29.0, 3.75, 0.85))

# ---------------------------------------------------------------- 9. module retention
# The L2 floor is the top of a 1.4 mm shelf, so a pocket would cut it through:
# the C3 gets additive rails instead (channel + front hard stop) so a USB-C plug
# cannot push the board around.
C3_TOP = 12.4
add(body, 'c3_front', 4.65, 5.85, -9.3, 9.3, L_C3[0], C3_TOP)
for sy in (-1, 1):
    add(body, 'c3_side', -18.15, 4.65, min(9.15*sy, 10.15*sy), max(9.15*sy, 10.15*sy), L_C3[0], C3_TOP)
    add(body, 'c3_back', -19.3, -18.15, min(5.2*sy, 9.3*sy), max(5.2*sy, 9.3*sy), L_C3[0], C3_TOP)
# battery leads hole through L1/L2 shelf
cut(body, 'wire_hole', 12.6, 14.4, -5.0, 5.0, L_BAT[1], L_C3[0])
# battery front stop tabs
add(body, 'tab', 13.2, 16.4, -25.5, -17.5, 2.0, 4.4)
add(body, 'tab', 13.2, 16.4, 17.5, 25.5, 2.0, 4.4)
chk(body, 'c3 rails')

# ---------------------------------------------------------------- 9b. L3 rails (TP4056 / boost) + wire holes
# TP4056 is 28 deep x 17 wide with the Type-C on the 17 mm edge: it runs
# front-to-back on the left, the boost (25 x 15) on the right, and the strip
# y -9 .. 11.5 stays empty so the L4 Dupont shafts have a way down.
PWR_TOP = 23.7
add(body, 'tp_front', 5.2, 5.9, -26.0, -8.35, L_PWR[0], PWR_TOP)     # resists the USB push
add(body, 'tp_right', -22.8, 5.3, -9.0, -8.35, L_PWR[0], PWR_TOP)
add(body, 'bst_front', 3.2, 4.0, 11.5, 26.5, L_PWR[0], PWR_TOP)
add(body, 'bst_left', -21.8, 3.2, 11.5, 12.15, L_PWR[0], PWR_TOP)
for (wx, wy) in ((2.6, -6.0), (2.6, 0.0), (2.6, 6.0), (2.6, 10.0)):
    boolean(body, cyl('wire', wx, wy, L_C3[1], L_PWR[0], 1.6))         # Ø3.2 L2<->L3 passages

# ---------------------------------------------------------------- 9c. L4 rails (MPU / QMC) + downward pin holes
SEN_TOP = 32.6
# Both sensors are turned 90 deg: their 8 / 6 pin rows now run along X, so each
# Dupont shaft is only ~3 mm wide in Y and both fit inside the empty strip
# between the TP4056 and the boost.
add(body, 'm_back',  -21.6, -20.4, -9.4, 8.4, L_SEN[0], SEN_TOP)
add(body, 'm_front', 0.0, 1.0, -9.4, 8.4, L_SEN[0], SEN_TOP)
add(body, 'm_left',  -20.5, 0.1, -9.4, -8.0, L_SEN[0], SEN_TOP)
add(body, 'mid',     -21.6, 1.0, 7.6, 8.4, L_SEN[0], SEN_TOP)
add(body, 'q_back',  -19.7, -18.5, 8.0, 21.4, L_SEN[0], SEN_TOP)
add(body, 'q_front', -4.5, -3.3, 8.0, 21.4, L_SEN[0], SEN_TOP)
# Dupont shafts: open clear down through the L4 floor and the L2/L3 shelf
SHAFT_BOT = 18.3
boolean(body, box('mpu_shaft', -19.80, -0.60, -8.00, -4.95, SHAFT_BOT, L_SEN[0]))
boolean(body, box('qmc_shaft', -17.40, -6.00, 8.00, 11.05, SHAFT_BOT, L_SEN[0]))
# extra L3 <-> L4 routing hole in the empty strip
boolean(body, cyl('l34_pass', 0.0, 2.0, L_SEN[0] - 1.2, L_SEN[0], 1.8))
chk(body, 'l3+l4 rails')

# ---------------------------------------------------------------- 10. obj_4 C3 clamp bosses (26 mm hole pitch)
for py in (-13.0, 13.0):
    boolean(body, cyl('boss', -15.51, py, L_C3[0], 12.2, 3.0), 'UNION')
    boolean(body, cyl('boss_pilot', -15.51, py, 9.4, 12.4, 0.85))

# ---------------------------------------------------------------- 11. appearance chamfer (before the imported fork)
for sy in (-1, 1):
    chamfer((-1, 0, 0), (0, sy, 0), (-26.0, 30.0*sy, 0.0))          # back vertical corners
    chamfer(N, (0, sy, 0), (28.0, 30.0*sy, 0.0))                    # slope side edges
    chamfer((-1, 0, 0), (0, 0, 1), (-26.0, 0.0, 37.0))              # top back edge
    chamfer((0, sy, 0), (0, 0, 1), (0.0, 30.0*sy, 37.0))            # top side edges
    chamfer((-1, 0, 0), (0, 0, -1), (-26.0, 0.0, 0.0))              # bottom back edge
    chamfer((0, sy, 0), (0, 0, -1), (0.0, 30.0*sy, 0.0))            # bottom side edges
chamfer((1, 0, 0), (0, 0, -1), (28.0, 0.0, 0.0))                    # front nose edge
chk(body, 'chamfer')

# ---------------------------------------------------------------- 12. GoPro fork (unchanged geometry)
bpy.ops.wm.stl_import(filepath=FORK_SRC, forward_axis='Y', up_axis='Z', use_mesh_validate=True)
fork = bpy.context.selected_objects[0]
fork.name = 'fork'
fork.matrix_world = Matrix.Translation(FORK_OFFSET) @ fork.matrix_world
bpy.context.view_layer.objects.active = fork
bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
boolean(fork, box('fcut', -500, 500, -500, 500, 0.2, 500))
boolean(body, fork, 'UNION', self_=True)
chk(body, 'fork')

# ---------------------------------------------------------------- 12. top lid pilot holes
for (px, py) in POSTS:
    boolean(body, cyl('pilot', px, py, 29.8, LID_BOTTOM + 1.0, 0.85))
chk(body, 'pilots')

# ---------------------------------------------------------------- 13. top lid
lid = box('lid', INX + 0.2, BX1, -INY + 0.2, INY - 0.2, LID_BOTTOM, BZ1 - 0.2)
boolean(lid, xform_box('flid', 700, 700, 700, R_CUT, P0_IN + N*350 + N*0.2))
for (px, py) in POSTS:
    boolean(lid, cyl('lscrew', px, py, LID_BOTTOM - 1, BZ1 + 1, 1.1))

# ---------------------------------------------------------------- 14. back cover
back = box('back', BX0, BX0 + 2.0, -27.2, 27.2, 1.0, 35.5)
for sy in (-1, 1):
    boolean(back, cyly('bscrew_h', -25.0, 24.0*sy, 8.3, 1.6, 1.1))
    boolean(back, cyly('bscrew_h', -25.0, 24.0*sy, 29.0, 1.6, 1.1))
# USB-C ports: C3 (Z 9.3..12.7) and TP4056 (Z 21.7..25.1)
boolean(back, box('u1', BX0 - 1, BX0 + 2.5, -5.0, 5.0, 9.4, 14.0))
boolean(back, box('u2', BX0 - 1, BX0 + 2.5, -22.0, -13.0, 21.8, 26.0))
# 1 mm countersink so the plug can seat fully
boolean(back, box('u1c', BX0 - 1, BX0 + 1.0, -7.0, 7.0, 8.9, 14.5))
boolean(back, box('u2c', BX0 - 1, BX0 + 1.0, -24.0, -11.0, 21.3, 26.5))
# rear backstops: keep the L3 modules from sliding back when a plug is pulled out
for (y0, y1, z0, z1, x1) in ((-26.0, -22.5, 21.6, 26.6, -22.8),
                             (-12.5, -9.0, 21.6, 26.6, -22.8),
                             (12.0, 17.0, 21.6, 27.2, -21.8),
                             (20.0, 25.5, 21.6, 27.2, -21.8)):
    boolean(back, box('rib', BX0 + 1.4, x1, y0, y1, z0, z1), 'UNION')

# ---------------------------------------------------------------- 15. appearance chamfer
def bevel(ob, width=0.5, seg=2, angle=45.0):
    bpy.context.view_layer.objects.active = ob
    for o in bpy.data.objects:
        o.select_set(False)
    ob.select_set(True)
    m = ob.modifiers.new('bevel', 'BEVEL')
    m.width = width
    m.segments = seg
    m.limit_method = 'ANGLE'
    m.angle_limit = math.radians(angle)
    m.use_clamp_overlap = True
    bpy.ops.object.modifier_apply(modifier=m.name)

for ob, w in ((lid, 0.5), (back, 0.5)):
    bevel(ob, w)

# ---------------------------------------------------------------- cleanup + report
for ob in (body, lid, back):
    bpy.context.view_layer.objects.active = ob
    bpy.ops.object.mode_set(mode='EDIT')
    bpy.ops.mesh.select_all(action='SELECT')
    bpy.ops.mesh.remove_doubles(threshold=0.001)
    bpy.ops.mesh.delete_loose()
    bpy.ops.mesh.normals_make_consistent(inside=False)
    bpy.ops.object.mode_set(mode='OBJECT')
    s = stats(ob)
    print('%-6s faces=%-6d nonmanifold_edges=%-4d  size=(%.2f, %.2f, %.2f)  min=(%.2f,%.2f,%.2f)' % (
        ob.name, s['faces'], s['nonmanifold'], s['size'].x, s['size'].y, s['size'].z,
        s['min'].x, s['min'].y, s['min'].z))

# ---------------------------------------------------------------- export
os.makedirs(OUT_DIR, exist_ok=True)
for ob, fn in ((body, 'v2_body.stl'), (lid, 'v2_lid.stl'), (back, 'v2_back_cover.stl')):
    bpy.ops.object.select_all(action='DESELECT')
    ob.select_set(True)
    bpy.context.view_layer.objects.active = ob
    bpy.ops.wm.stl_export(filepath=os.path.join(OUT_DIR, fn),
                          export_selected_objects=True, global_scale=1.0,
                          use_scene_unit=False, ascii_format=False,
                          forward_axis='Y', up_axis='Z', apply_modifiers=True)
    print('exported', fn)
