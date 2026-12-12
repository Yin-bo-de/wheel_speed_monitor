import bpy, bmesh, math, os
from mathutils import Vector, Matrix

# ---------------------------------------------------------------- paths
OUT_DIR  = "/Users/yinbo/AI_Project/wheel_speed_monitor/oled_display/case-model-3d/version-2-0"
FORK_SRC = "/Users/yinbo/AI_Project/wheel_speed_monitor/oled_display/case-model-3d/version-1-0/obj_7_gopro_mount.stl"
FORK_OFFSET = Vector((-357.99, 145.25, 0.0))   # fork hole axis -> X=0, Y=0

# ---------------------------------------------------------------- frame
# +X = front (screen faces +X/+Z), +Y = width, +Z = up. Z=0 = base underside.
A30   = math.radians(30.0)
N     = Vector((math.cos(A30), 0.0, math.sin(A30)))       # front face outward normal
U     = Vector((-math.sin(A30), 0.0, math.cos(A30)))      # up along the inclined face
YV    = Vector((0.0, 1.0, 0.0))
P0    = Vector((28.0, 0.0, 0.0))                          # bottom front edge point

BX0, BX1 = -26.0, 28.0      # depth 54
BY       = 30.0             # width 60  (<= 66 required)
BZ1      = 37.0             # height
WALL     = 3.0
FLOOR    = 2.0
INX      = BX0 + WALL       # -23
INY      = BY - WALL        # 27

FACE_LEN = BZ1 / math.cos(A30)                            # incline length
CP    = P0 + U * (FACE_LEN / 2.0)
PANEL_T = 7.0
P0_IN = P0 - N * PANEL_T

# layer cavities (z0, z1): battery / C3 / power / sensors  (bottom -> top)
L_BAT  = (2.0, 7.6)
L_C3   = (9.0, 19.3)
L_PWR  = (20.7, 28.2)
L_SEN  = (29.4, 34.5)
LID_BOTTOM = 34.5

R_PANEL = Matrix.Rotation(math.radians(-120.0), 4, 'Y')  # local X->U, local Z->-N
R_CUT   = Matrix.Rotation(math.radians(60.0), 4, 'Y')    # local Z->N

# ---------------------------------------------------------------- helpers
def obj_from(name, verts, faces):
    me = bpy.data.meshes.new(name)
    me.from_pydata([tuple(v) for v in verts], [], faces)
    me.validate()
    me.update()
    ob = bpy.data.objects.new(name, me)
    bpy.context.collection.objects.link(ob)
    return ob

def box(name, x0, x1, y0, y1, z0, z1):
    v = [(x0,y0,z0),(x1,y0,z0),(x1,y1,z0),(x0,y1,z0),
         (x0,y0,z1),(x1,y0,z1),(x1,y1,z1),(x0,y1,z1)]
    f = [(0,3,2,1),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7)]
    return obj_from(name, v, f)

def xform_box(name, sx, sy, sz, rot, loc):
    b = box(name, -sx/2, sx/2, -sy/2, sy/2, -sz/2, sz/2)
    b.matrix_world = Matrix.Translation(loc) @ rot
    return b

def panel_box(name, a, b, c, A, B2, C):
    """panel-local: a along U, b along Y, c into the panel (positive = inwards)"""
    loc = CP + U*a + YV*b - N*c
    return xform_box(name, A, B2, C, R_PANEL, loc)

def cyl(name, x, y, z0, z1, r, seg=32):
    verts, faces = [], []
    for i in range(seg):
        t = 2*math.pi*i/seg
        verts.append((x + r*math.cos(t), y + r*math.sin(t), z0))
    for i in range(seg):
        t = 2*math.pi*i/seg
        verts.append((x + r*math.cos(t), y + r*math.sin(t), z1))
    for i in range(seg):
        j = (i+1) % seg
        faces.append((i, j, j+seg, i+seg))
    faces.append(tuple(range(seg-1, -1, -1)))
    faces.append(tuple(range(seg, 2*seg)))
    return obj_from(name, verts, faces)

def boolean(target, cutter, op='DIFFERENCE', self_=False):
    bpy.context.view_layer.objects.active = target
    m = target.modifiers.new('bool', 'BOOLEAN')
    m.operation = op
    m.object = cutter
    m.solver = 'EXACT'
    try:
        m.use_self = self_
        m.use_hole_tolerant = self_
    except Exception:
        pass
    bpy.ops.object.modifier_apply(modifier=m.name)
    bpy.data.objects.remove(cutter, do_unlink=True)

def cut(t, name, x0,x1,y0,y1,z0,z1):
    boolean(t, box(name, x0,x1,y0,y1,z0,z1))
    return t

def add(t, name, x0,x1,y0,y1,z0,z1):
    boolean(t, box(name, x0,x1,y0,y1,z0,z1), 'UNION')
    return t

def wipe():
    for ob in list(bpy.data.objects):
        bpy.data.objects.remove(ob, do_unlink=True)
    for coll in (bpy.data.meshes, bpy.data.materials):
        for b in list(coll):
            if b.users == 0:
                coll.remove(b)

def chk(ob, tag):
    s = stats(ob)
    print('  [%-10s] faces=%-5d nonman=%-3d min=(%.2f,%.2f,%.2f) max=(%.2f,%.2f,%.2f)' % (
        tag, s['faces'], s['nonmanifold'], s['min'].x, s['min'].y, s['min'].z,
        s['max'].x, s['max'].y, s['max'].z))


def stats(ob):
    me = ob.data
    bm = bmesh.new(); bm.from_mesh(me)
    nonman = sum(1 for e in bm.edges if not e.is_manifold)
    bm.free()
    bb = [ob.matrix_world @ Vector(c) for c in ob.bound_box]
    mn = Vector((min(p.x for p in bb), min(p.y for p in bb), min(p.z for p in bb)))
    mx = Vector((max(p.x for p in bb), max(p.y for p in bb), max(p.z for p in bb)))
    return dict(faces=len(me.polygons), nonmanifold=nonman, min=mn, max=mx, size=mx-mn)


def bscrew_x(name, y, z, seg=24):
    """M2.5 pilot along X with a 0.3x45 deg countersink at the boss entry x=-23."""
    r, rc = 1.025, 1.325
    rings = ((-27.0, r), (-23.0, rc), (-22.7, r), (-19.5, r))
    verts, faces = [], []
    for (x, rr) in rings:
        for i in range(seg):
            t = 2*math.pi*i/seg
            verts.append((x, y + rr*math.cos(t), z + rr*math.sin(t)))
    for k in range(len(rings) - 1):
        for i in range(seg):
            j = (i+1) % seg
            a, b = k*seg + i, k*seg + j
            c, d = (k+1)*seg + j, (k+1)*seg + i
            faces.append((a, b, c, d))
    faces.append(tuple(range(seg-1, -1, -1)))
    faces.append(tuple(range((len(rings)-1)*seg, len(rings)*seg)))
    return obj_from(name, verts, faces)
