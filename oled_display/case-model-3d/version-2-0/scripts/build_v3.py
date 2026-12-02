exec(open('/Users/yinbo/AI_Project/wheel_speed_monitor/oled_display/case-model-3d/version-2-0/scripts/lib.py').read())

wipe()

def cyly(name, xc, y, z, half, r, seg=24):
    """cylinder along X"""
    c = cyl(name, 0.0, 0.0, -half, half, r, seg)
    c.matrix_world = Matrix.Translation((xc, y, z)) @ Matrix.Rotation(math.radians(90), 4, 'Y')
    return c

# ---------------------------------------------------------------- tray baseline
# v3 = v2 with L2 / L3 / L4 turned into pull-out trays that slide in from the
# back cover.  Every tray sits on the existing shelf, so no height is eaten
# below the shelf.  Modules rise by the tray floor thickness.
T_L2 = 0.8          # L2 floor: 0.8 keeps 0.3 between obj_4 (19.0) and shelf B (19.3)
T_L3 = 1.0
T_L4 = 1.0
YH_L2 = 21.7        # back-cover screw blocks end at y = +-22; keep 0.3
YH_L3 = 25.5
YH_L4 = 21.3        # top-lid M2 posts stand at y = +-25.5, r 4 -> inner face 21.5

FL_L2 = L_C3[0]             # 9.0  floor of the L2 tray
FL_L3 = L_PWR[0]            # 20.7
FL_L4 = L_SEN[0]            # 29.4
TOP_L2 = FL_L2 + T_L2       # 9.8
TOP_L3 = FL_L3 + T_L3       # 21.7
TOP_L4 = FL_L4 + T_L4       # 30.4

# L4 sensor header corridors (x0, x1, y0, y1).  The Dupont connectors hang down
# through them, so the body, the L3 tray and the L4 tray must use the same box.
MPU_HDR = (-20.20, -0.60, -6.44, -3.50)   # MPU 8-pin row, under its +Y long edge
QMC_HDR = (-17.45, -4.35, 5.40, 8.34)     # QMC 5-pin row, under its -Y short edge
# boost power wires down to the L2 cavity: x centre, y pair (7.2 apart, on the
# boost centreline).  The L3 tray floor and shelf B get the same two holes.
BOOST_PWR = (-21.2, (13.45, 20.65))

# ---------------------------------------------------------------- 1. outer body
body = box('body', BX0, BX1, -BY, BY, 0.0, BZ1)
boolean(body, xform_box('frontcut', 700, 700, 700, R_CUT, P0 + N*350))

# appearance chamfer (1.0 x 45 deg) -- applied at the very end, see section 11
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

# ---------------------------------------------------------------- 6. corner screw posts (top lid, M2.5)
POSTS = [(-17.0, -24.7), (-17.0, 24.7), (-6.0, -24.7), (-6.0, 24.7)]
for (px, py) in POSTS:
    boolean(body, cyl('post', px, py, L_SEN[0], LID_BOTTOM, 3.2), 'UNION')

# ---------------------------------------------------------------- 7. wall wire grooves
for sy in (-1, 1):
    y0, y1 = (INY, BY - 1.0) if sy > 0 else (-BY + 1.0, -INY)
    cut(body, 'groove', -15.5, -7.5, y0, y1, L_BAT[0], LID_BOTTOM - 0.6)
chk(body, 'posts+grove')

# ---------------------------------------------------------------- 8. back-cover screw blocks (4x M2.5, horizontal)
# Blocks stop at y = +-22 (not 19) so a tray floor can slide past them: anything
# reaching into the tray floor band would block the drawer on the way in, and a
# rear-corner notch cannot help because the floor sweeps the whole block length.
for sy in (-1, 1):
    for (z0, z1) in ((7.6, 11.1), (27.5, 31.2)):  # upper block starts 0.7 low to enclose the M2.5 pilot
        add(body, 'bblock', -23.0, -19.0, min(22.0, 22.0*sy) if sy > 0 else -27.0,
            27.0 if sy > 0 else -22.0, z0, z1)
for sy in (-1, 1):
    boolean(body, bscrew_x('bscrew', 24.0*sy, 9.35))
    boolean(body, bscrew_x('bscrew', 24.0*sy, 29.25))

# ---------------------------------------------------------------- 9. L2 floor features left in the body
# The C3 rails and the two obj_4 bosses now live on the L2 tray; the body keeps
# only the battery lead hole through shelf A.  L1 (battery bay) stays as is.
cut(body, 'wire_hole', 12.6, 14.4, -5.0, 5.0, L_BAT[1], L_C3[0])
# battery front stop tabs
add(body, 'tab', 13.2, 16.4, -25.5, -17.5, 2.0, 4.4)
add(body, 'tab', 13.2, 16.4, 17.5, 25.5, 2.0, 4.4)
chk(body, 'L2 body')

# ---------------------------------------------------------------- 9b. L3: passages only (rails live on the tray)
for (wx, wy) in ((2.6, -6.0), (2.6, 0.0), (2.6, 6.0), (2.6, 10.0)):
    boolean(body, cyl('wire', wx, wy, L_C3[1], L_PWR[0], 1.6))         # O3.2 L2<->L3 passages
for wy in BOOST_PWR[1]:                                               # boost power wires -> L2
    boolean(body, cyl('pwr', BOOST_PWR[0], wy, L_C3[1], L_PWR[0], 1.6))

# ---------------------------------------------------------------- 9c. L4: Dupont shafts + L3<->L4 pass
# The shafts open straight down through shelf C and shelf B so the Dupont
# shafts can reach the empty middle strip of the L3 tray.
SHAFT_BOT = 18.3
boolean(body, box('mpu_shaft', *MPU_HDR, SHAFT_BOT, L_SEN[0]))
boolean(body, box('qmc_shaft', *QMC_HDR, SHAFT_BOT, L_SEN[0]))
boolean(body, cyl('l34_pass', 0.0, 2.0, L_SEN[0] - 1.2, L_SEN[0], 1.8))
chk(body, 'L3+L4 body')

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
    boolean(body, cyl('pilot', px, py, 29.8, LID_BOTTOM + 1.0, 1.025))
chk(body, 'pilots')

# ---------------------------------------------------------------- 12b. lid pry slot
# The lid sits 0.2 below the body top with 0.2 clearance all round; with the four
# screws out there is nothing to grab.  This notch turns the 1 mm rear lip behind
# the lid edge into a 12 mm wide window, leaving a 1.2 mm vertical channel between
# the back cover and the lid.  A 1 mm blade drops down that channel and hooks the
# lid's underside (the cavity below is open); the back cover closes the slot from
# behind and the L4 pull handle stays 1.0 below the lid bottom.
PRY_LID = (-24.0, -21.6, -6.0, 6.0, LID_BOTTOM, BZ1 + 0.2)
cut(body, 'lid_pry', *PRY_LID)
chk(body, 'lid pry')

# ---------------------------------------------------------------- 13. top lid
lid = box('lid', INX + 0.2, BX1, -INY + 0.2, INY - 0.2, LID_BOTTOM, BZ1 - 0.2)
boolean(lid, xform_box('flid', 700, 700, 700, R_CUT, P0_IN + N*350 + N*0.2))
for (px, py) in POSTS:
    boolean(lid, cyl('lscrew', px, py, LID_BOTTOM - 1, BZ1 + 1, 1.4))

# ---------------------------------------------------------------- 14. back cover
back = box('back', BX0, BX0 + 2.0, -27.2, 27.2, 1.0, 35.5)
for sy in (-1, 1):
    boolean(back, cyly('bscrew_h', -25.0, 24.0*sy, 9.35, 1.6, 1.4))
    boolean(back, cyly('bscrew_h', -25.0, 24.0*sy, 29.25, 1.6, 1.4))
# USB-C ports follow the tray: C3 +0.8 (9.8..14.0), TP4056 +0.2 (21.7..26.7)
boolean(back, box('u1', BX0 - 1, BX0 + 2.5, -5.0, 5.0, 10.2, 14.8))
boolean(back, box('u2', BX0 - 1, BX0 + 2.5, -20.5, -11.5, 22.0, 26.2))
# 1 mm countersink so the plug can seat fully
boolean(back, box('u1c', BX0 - 1, BX0 + 1.0, -7.0, 7.0, 9.7, 15.3))
boolean(back, box('u2c', BX0 - 1, BX0 + 1.0, -22.5, -9.5, 21.5, 26.7))
# rear backstops: keep the L3 modules from sliding back when a plug is pulled out.
# z0 = 21.8 so the ribs clear the L3 tray floor (top 21.7).  The boost pocket now
# has its own back wall on the tray, so it needs no rib.
for (y0, y1, z0, z1, x1) in ((-24.2, -20.9, 21.8, 26.6, -22.8),
                             (-11.1, -7.7, 21.8, 26.6, -22.8)):
    boolean(back, box('rib', BX0 + 1.4, x1, y0, y1, z0, z1), 'UNION')

# back-cover pry notch: a 10 x 1.3 window in the top edge, through the plate.
# A pick goes in from behind and hooks the lower edge to pull the cover out.
cut(back, 'back_pry', BX0 - 0.5, BX0 + 2.5, -5.0, 5.0, 34.2, 35.7)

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

# ---------------------------------------------------------------- 16. trays
# Shell: floor plate + inclined front edge (same cutter as the cavity front,
# pushed 0.2 out so the tray cannot fuse with the panel inner face).
def tray_shell(name, zb, th, yh):
    t = box(name, INX, BX1 + 6, -yh, yh, zb, zb + th)
    # stop 0.2 short of the panel inner face so the tray cannot weld itself to it
    boolean(t, xform_box('tfin_' + name, 700, 700, 700, R_CUT, P0_IN + N*349.8))
    return t

def tcut(t, name, x0, x1, y0, y1, z0, z1):
    boolean(t, box(name + '_' + t.name, x0, x1, y0, y1, z0, z1))
    return t

def tadd(t, name, x0, x1, y0, y1, z0, z1):
    boolean(t, box(name + '_' + t.name, x0, x1, y0, y1, z0, z1), 'UNION')
    return t

# ---------------- L2 tray (C3 + obj_4 clamp)
tl2 = tray_shell('tray_l2', FL_L2, T_L2, YH_L2)
tl2z1 = TOP_L2 + 3.4                                     # rail top 13.2
tcut(tl2, 'wh', 12.6, 14.4, -5.0, 5.0, FL_L2 - 0.3, TOP_L2 + 0.3)   # battery leads
tadd(tl2, 'hnd', INX, -22.0, 9.0, 19.0, FL_L2, 18.5)               # pull handle
tadd(tl2, 'c3f', 4.65, 5.85, -9.3, 9.3, TOP_L2 - 0.2, tl2z1)
for sy in (-1, 1):
    tadd(tl2, 'c3s', -18.15, 4.65, min(9.15*sy, 10.15*sy), max(9.15*sy, 10.15*sy), TOP_L2 - 0.2, tl2z1)
    tadd(tl2, 'c3b', -19.3, -18.15, min(5.2*sy, 9.3*sy), max(5.2*sy, 9.3*sy), TOP_L2 - 0.2, tl2z1)
for py in (-13.0, 13.0):                                 # obj_4 clamp bosses (+0.8)
    boolean(tl2, cyl('boss', -15.51, py, TOP_L2 - 0.2, 13.0, 3.0), 'UNION')
    boolean(tl2, cyl('boss_pilot', -15.51, py, 10.2, 13.2, 0.85))
# the front-wall cable slot must stay open behind the tray
boolean(tl2, panel_box('cslot_tray', 0, 0, 6.6, 4.0, 14.0, 3.2))

# ---------------- L3 tray (TP4056 + boost)
tl3 = tray_shell('tray_l3', FL_L3, T_L3, YH_L3)
tl3z1 = TOP_L3 + 2.2                                     # rail top 23.9 (front wall slopes in)
tcut(tl3, 'mpu', *MPU_HDR, FL_L3 - 0.3, TOP_L3 + 0.3)
tcut(tl3, 'qmc', *QMC_HDR, FL_L3 - 0.3, TOP_L3 + 0.3)
for (wx, wy) in ((2.6, -6.0), (2.6, 0.0), (2.6, 6.0), (2.6, 10.0)):
    boolean(tl3, cyl('wire_t', wx, wy, FL_L3 - 0.3, TOP_L3 + 0.3, 1.6))
tadd(tl3, 'hnd', INX, -22.0, -4.0, 4.0, FL_L3, 27.0)               # pull handle (middle channel)
# TP4056 28 x 17, USB-C leaves at -X through the back cover: back edge is the
# tray edge (the cover ribs take the plug push), the other three sides get walls
tadd(tl3, 'tpf', 5.4, 6.0, -25.5, -6.54, TOP_L3 - 0.2, tl3z1)
tadd(tl3, 'tpr', -22.8, 6.0, -7.3, -6.54, TOP_L3 - 0.2, tl3z1)
tadd(tl3, 'tpn', -22.8, 6.0, -25.5, -24.7, TOP_L3 - 0.2, tl3z1)
# boost 25 x 14.5: closed pocket, back wall split into two tabs so the two
# power-wire holes underneath stay reachable from above
tadd(tl3, 'bstf', 3.2, 4.0, 8.5, 25.5, TOP_L3 - 0.2, tl3z1)
tadd(tl3, 'bstb', -23.0, -22.2, 8.4, 11.65, TOP_L3 - 0.2, tl3z1)
tadd(tl3, 'bstc', -23.0, -22.2, 22.45, 25.5, TOP_L3 - 0.2, tl3z1)
tadd(tl3, 'bstl', -22.3, 3.3, 8.5, 9.6, TOP_L3 - 0.2, tl3z1)
tadd(tl3, 'bstp', -22.3, 3.3, 24.5, 25.5, TOP_L3 - 0.2, tl3z1)
for wy in BOOST_PWR[1]:                                            # power wires -> L2
    boolean(tl3, cyl('pwr_t', BOOST_PWR[0], wy, FL_L3 - 0.3, TOP_L3 + 0.3, 1.6))

# ---------------- L4 tray (MPU6050 + QMC5883P)
# Each sensor gets a closed 4-wall pocket, 0.2 clearance per side.  The header
# edge is the open side of the pocket: its wall sits outside the board and the
# floor is cut exactly at the header corridor, so the board drops in from above
# and its connector hangs into the L3 cavity.
tl4 = tray_shell('tray_l4', FL_L4, T_L4, YH_L4)
tl4z1 = TOP_L4 + 2.0                                     # rail top 32.4 (front wall slopes in)
tcut(tl4, 'mpu', *MPU_HDR, FL_L4 - 0.3, TOP_L4 + 0.3)
tcut(tl4, 'qmc', *QMC_HDR, FL_L4 - 0.3, TOP_L4 + 0.3)
tadd(tl4, 'hnd', INX, -22.0, -4.0, 4.0, FL_L4, 33.5)               # pull handle
# MPU6050 20.4 x 15.6, 8-pin row on its +Y long edge -> board sits on the -Y side
tadd(tl4, 'mb', -21.6, -20.8, -21.3, -2.3, TOP_L4 - 0.2, tl4z1)
tadd(tl4, 'mf', 0.0, 1.0, -21.3, -2.3, TOP_L4 - 0.2, tl4z1)
tadd(tl4, 'ml', -20.9, 0.1, -21.3, -19.5, TOP_L4 - 0.2, tl4z1)
tadd(tl4, 'mr', -20.9, 0.1, -3.5, -2.3, TOP_L4 - 0.2, tl4z1)
# QMC5883P 13.5 x 14.3, 5-pin row on its -Y short edge -> board sits on the +Y side
tadd(tl4, 'qb', -19.05, -17.85, 4.4, 21.3, TOP_L4 - 0.2, tl4z1)
tadd(tl4, 'qf', -3.95, -2.75, 4.4, 21.3, TOP_L4 - 0.2, tl4z1)
tadd(tl4, 'qn', -17.95, -3.85, 4.4, 5.4, TOP_L4 - 0.2, tl4z1)
tadd(tl4, 'qp', -17.95, -3.85, 20.1, 21.3, TOP_L4 - 0.2, tl4z1)
# L3<->L4 routing hole: cut last and full height, it now sits in the free middle
boolean(tl4, cyl('l34_t', 0.0, 2.0, FL_L4 - 0.3, tl4z1 + 0.3, 1.8))

# ---------------------------------------------------------------- cleanup + report
for ob in (body, lid, back, tl2, tl3, tl4):
    bpy.context.view_layer.objects.active = ob
    bpy.ops.object.mode_set(mode='EDIT')
    bpy.ops.mesh.select_all(action='SELECT')
    bpy.ops.mesh.remove_doubles(threshold=0.001)
    bpy.ops.mesh.delete_loose()
    bpy.ops.mesh.normals_make_consistent(inside=False)
    bpy.ops.object.mode_set(mode='OBJECT')
    s = stats(ob)
    print('%-9s faces=%-6d nonmanifold_edges=%-4d  size=(%.2f, %.2f, %.2f)  min=(%.2f,%.2f,%.2f)' % (
        ob.name, s['faces'], s['nonmanifold'], s['size'].x, s['size'].y, s['size'].z,
        s['min'].x, s['min'].y, s['min'].z))

# ---------------------------------------------------------------- interference check
def vol_of(ob):
    bm = bmesh.new(); bm.from_mesh(ob.data)
    v = abs(bm.calc_volume()); bm.free(); return v

def clash(a, b, tag):
    da = a.copy(); da.data = a.data.copy(); bpy.context.collection.objects.link(da)
    db = b.copy(); db.data = b.data.copy(); bpy.context.collection.objects.link(db)
    boolean(da, db, 'INTERSECT')
    print('  clash %-22s vol=%.3f mm3' % (tag, vol_of(da)))
    bpy.data.objects.remove(da, do_unlink=True)

print('=== interference ===')
for t in (tl2, tl3, tl4):
    clash(t, body, t.name + ' x body')
    clash(t, back, t.name + ' x back')
    clash(t, lid, t.name + ' x lid')
clash(tl2, tl3, 'l2 x l3')
clash(tl3, tl4, 'l3 x l4')

# a tray that only fits in its final position is useless: sweep it in along X
def sweep(t, tag):
    worst = 0.0
    for d in range(0, 42, 2):
        da = t.copy(); da.data = t.data.copy(); bpy.context.collection.objects.link(da)
        da.location.x = -float(d)
        db = body.copy(); db.data = body.data.copy(); bpy.context.collection.objects.link(db)
        boolean(da, db, 'INTERSECT')
        v = vol_of(da)
        bpy.data.objects.remove(da, do_unlink=True)
        if v > worst:
            worst = v
    print('  sweep %-16s worst=%.3f mm3' % (tag, worst))

print('=== insertion sweep (tray pulled back along -X) ===')
for t in (tl2, tl3, tl4):
    sweep(t, t.name)

# ---------------------------------------------------------------- export
os.makedirs(OUT_DIR, exist_ok=True)
EXPORT = ((body, 'v2_body.stl'), (tl2, 'v2_tray_l2.stl'), (tl3, 'v2_tray_l3.stl'),
          (tl4, 'v2_tray_l4.stl'), (lid, 'v2_lid.stl'), (back, 'v2_back_cover.stl'))
for ob, fn in EXPORT:
    bpy.ops.object.select_all(action='DESELECT')
    ob.select_set(True)
    bpy.context.view_layer.objects.active = ob
    bpy.ops.wm.stl_export(filepath=os.path.join(OUT_DIR, fn),
                          export_selected_objects=True, global_scale=1.0,
                          use_scene_unit=False, ascii_format=False,
                          forward_axis='Y', up_axis='Z', apply_modifiers=True)
    print('exported', fn)
