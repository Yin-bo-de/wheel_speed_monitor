import bpy, math
from mathutils import Vector

A30 = math.radians(30.0)
N = Vector((math.cos(A30), 0.0, math.sin(A30)))
U = Vector((-math.sin(A30), 0.0, math.cos(A30)))
YV = Vector((0.0, 1.0, 0.0))
P0 = Vector((28.0, 0.0, 0.0))
CP = P0 + U * (37.0 / math.cos(A30) / 2.0)

body = bpy.data.objects.get('body')
if body is None:
    raise RuntimeError('body missing')
mw = body.matrix_world
inv = mw.inverted()


def probe(a, b, cstart=-9.0):
    o = CP + U * a + YV * b - N * cstart
    ol = inv @ o
    dl = (inv.to_3x3() @ (-N)).normalized()
    hits = []
    p = ol
    for _ in range(14):
        r, loc, nor, idx = body.ray_cast(p, dl, distance=300.0)
        if not r:
            break
        hits.append(round(-((mw @ loc) - CP).dot(N), 2))
        p = loc + dl * 0.02
    return hits


print('=== v2 screen pocket map : first hit c (panel depth) ===')
for ib in range(-6, 7):
    b = ib * 2.5
    row = []
    for ia in range(-9, 10):
        a = ia * 2.0
        h = probe(a, b)
        row.append('%5.1f' % h[0] if h else ' none')
    print('b=%6.2f ' % b + ' '.join(row))

print()
print('=== vertical profile through pocket centre (a=0,b=0) ===')
print(probe(0.0, 0.0))
print('=== (a=0,b=6) ===')
print(probe(0.0, 6.0))
print('=== (a=12,b=0) ===')
print(probe(12.0, 0.0))

# layer clearances: front inner face X at each layer mid height
print()
for name, z in [('L1 bat', 4.7), ('L2 c3', 14.0), ('L3 pwr', 24.4), ('L4 sen', 32.0)]:
    print('%s z=%.1f  X_inner=%.2f' % (name, z, 21.94 - (z + 3.5) * math.tan(A30)))
