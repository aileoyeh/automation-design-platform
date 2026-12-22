"""首頁設備立體圖：建模、打光、算圖。
用法：python scene.py <輸出資料夾> [寬度] [取樣數]
輸出 machine.png（透明底）、id.png（每個零件一個灰階值）、anchors.json（零件在圖上的位置）
"""
import bpy, bmesh, math, sys, json, os
from mathutils import Vector, Matrix
OUT, W, SPP = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 1000, int(sys.argv[3]) if len(sys.argv) > 3 else 24
H = int(W * 0.52)
os.makedirs(OUT, exist_ok=True)
IDS = ['adp-disp','disp-plat','slide','toyo','vlift','epson','drive','belt','misumi','bearing','gear','rack','spur','indexer','conveyor',
       'vac-gen','vac','spring','oring','cylinder','motor','gripper','bolt','press','screwer','beam','fits','pin','safety','vision','takt','units']
bpy.ops.wm.read_factory_settings(use_empty=True)
S = bpy.context.scene
objs = []

# ---------- 材質 ----------
def mat(name, col, metal=0., rough=.4, trans=0., emit=0., coat=0., ior=1.45, alpha=1.):
    m = bpy.data.materials.new(name); m.use_nodes = True
    b = m.node_tree.nodes.get('Principled BSDF')
    b.inputs['Base Color'].default_value = (*col, 1)
    b.inputs['Metallic'].default_value = metal; b.inputs['Roughness'].default_value = rough
    b.inputs['Transmission Weight'].default_value = trans; b.inputs['IOR'].default_value = ior
    b.inputs['Coat Weight'].default_value = coat; b.inputs['Alpha'].default_value = alpha
    if emit: b.inputs['Emission Color'].default_value = (*col, 1); b.inputs['Emission Strength'].default_value = emit
    return m
ALU = mat('alu', (.60,.625,.65), 1, .34)
ALUD = mat('alud', (.50,.53,.56), 1, .38)
STEEL = mat('steel', (.80,.81,.82), 1, .16)
DARK = mat('dark', (.028,.032,.038), .3, .38)
BLACK = mat('black', (.012,.012,.014), 0, .5)
WHITE = mat('white', (.80,.81,.82), 0, .32, coat=.4)
GREY = mat('grey', (.30,.32,.345), 0, .42, coat=.2)
BLUE = mat('blue', (.012,.10,.52), 0, .35, coat=.5)
YEL = mat('yel', (.90,.52,.01), 0, .38, coat=.4)
COP = mat('copper', (.80,.42,.20), 1, .26)
BRASS = mat('brass', (.83,.62,.28), 1, .25)
AMB = mat('amber', (.95,.55,.10), 0, .12, trans=.75)
GLASS = mat('glass', (.93,.97,1.), 0, .03, trans=1, ior=1.12)
RUB = mat('rubber', (.10,.012,.012), 0, .5)
PCB = mat('pcb', (.01,.16,.10), 0, .4, coat=.4)
RED = mat('red', (.75,.02,.015), 0, .25, emit=.5)
GRN = mat('grn', (.01,.50,.10), 0, .25, emit=2.2)
AMBL = mat('ambl', (.95,.42,.01), 0, .25, emit=.6)
SCR = mat('scr', (.05,.22,.62), 0, .2, emit=1.1)
BEAM = mat('beamlight', (.55,.75,1.), 0, .5, emit=.5, alpha=.16)

# ---------- 基本形 ----------
def add(me, pid, m, bev=0., smooth=True):
    o = bpy.data.objects.new(pid or 'env', me); S.collection.objects.link(o)
    me.materials.append(m); o['pid'] = pid or ''
    if smooth:
        me.shade_smooth(); me.set_sharp_from_angle(angle=math.radians(35))
    if bev:
        b = o.modifiers.new('b', 'BEVEL'); b.width = bev; b.segments = 3; b.limit_method = 'ANGLE'; b.angle_limit = math.radians(40)
    objs.append(o); return o
def frombm(bm, pid, m, bev=0., M=None):
    if M is not None: bm.transform(M)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    me = bpy.data.meshes.new('m'); bm.to_mesh(me); bm.free(); return add(me, pid, m, bev)
def box(pid, m, x0, x1, y0, y1, z0, z1, bev=.018, M=None):
    bm = bmesh.new(); bmesh.ops.create_cube(bm, size=1)
    T = Matrix.Translation(((x0+x1)/2, (y0+y1)/2, (z0+z1)/2)) @ Matrix.Diagonal((abs(x1-x0), abs(y1-y0), abs(z1-z0), 1))
    return frombm(bm, pid, m, min(bev, min(abs(x1-x0), abs(y1-y0), abs(z1-z0))*.3), (M @ T) if M is not None else T)
def axis(p, q):
    p, q = Vector(p), Vector(q); d = q-p
    return Matrix.Translation((p+q)/2) @ d.to_track_quat('Z', 'Y').to_matrix().to_4x4(), d.length
def cyl(pid, m, p, q, r, r2=None, bev=.01, n=64):
    M, L = axis(p, q); bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, segments=n, radius1=r, radius2=r if r2 is None else r2, depth=L)
    return frombm(bm, pid, m, min(bev, L*.3, r*.3), M)
def poly(pid, m, pts, p, q, bev=0., holes=0, n=48):
    """沿 p→q 擠出 2D 外形；holes = 中心孔半徑"""
    M, L = axis(p, q); bm = bmesh.new()
    k = len(pts)
    if holes:
        inner = []
        for (x, y) in pts:
            a = math.atan2(y, x); inner.append((holes*math.cos(a), holes*math.sin(a)))
        V = [[bm.verts.new((x, y, z)) for (x, y) in ring] for z in (-L/2, L/2) for ring in (pts, inner)]
        for i in range(k):
            j = (i+1) % k
            bm.faces.new((V[0][i], V[0][j], V[2][j], V[2][i])); bm.faces.new((V[1][i], V[1][j], V[3][j], V[3][i]))
            bm.faces.new((V[0][i], V[0][j], V[1][j], V[1][i])); bm.faces.new((V[2][i], V[2][j], V[3][j], V[3][i]))
    else:
        a = [bm.verts.new((x, y, -L/2)) for x, y in pts]; b = [bm.verts.new((x, y, L/2)) for x, y in pts]
        bm.faces.new(a); bm.faces.new(b)
        for i in range(k): bm.faces.new((a[i], a[(i+1) % k], b[(i+1) % k], b[i]))
    return frombm(bm, pid, m, bev, M)
def ring(pid, m, p, q, ro, ri, bev=.006, n=72):
    return poly(pid, m, [(ro*math.cos(2*math.pi*i/n), ro*math.sin(2*math.pi*i/n)) for i in range(n)], p, q, bev, ri)
def torus(pid, m, c, ax, R, r):
    bm = bmesh.new(); n, k = 72, 16
    V = [[bm.verts.new(((R+r*math.cos(b*2*math.pi/k))*math.cos(a*2*math.pi/n), (R+r*math.cos(b*2*math.pi/k))*math.sin(a*2*math.pi/n), r*math.sin(b*2*math.pi/k))) for b in range(k)] for a in range(n)]
    for a in range(n):
        for b in range(k): bm.faces.new((V[a][b], V[(a+1) % n][b], V[(a+1) % n][(b+1) % k], V[a][(b+1) % k]))
    return frombm(bm, pid, m, 0, Matrix.Translation(c) @ Vector(ax).to_track_quat('Z', 'Y').to_matrix().to_4x4())
def ball(pid, m, c, r):
    bm = bmesh.new(); bmesh.ops.create_uvsphere(bm, u_segments=32, v_segments=20, radius=r)
    return frombm(bm, pid, m, 0, Matrix.Translation(c))
def tube(pid, m, pts, r, smooth=True):
    cu = bpy.data.curves.new('c', 'CURVE'); cu.dimensions = '3D'; cu.bevel_depth = r; cu.bevel_resolution = 5; cu.resolution_u = 14; cu.use_fill_caps = True
    sp = cu.splines.new('BEZIER' if smooth else 'POLY')
    if smooth:
        sp.bezier_points.add(len(pts)-1)
        for b, p in zip(sp.bezier_points, pts): b.co = p; b.handle_left_type = b.handle_right_type = 'AUTO'
    else:
        sp.points.add(len(pts)-1)
        for b, p in zip(sp.points, pts): b.co = (*p, 1)
    dg = bpy.context.evaluated_depsgraph_get(); o = bpy.data.objects.new('t', cu); S.collection.objects.link(o); dg.update()
    me = bpy.data.meshes.new_from_object(o.evaluated_get(dg)); bpy.data.objects.remove(o); me.materials.clear(); return add(me, pid, m)
def helix(pid, m, p, q, R, r, turns):
    M, L = axis(p, q); n = int(turns*28)
    return tube(pid, m, [M @ Vector((R*math.cos(2*math.pi*turns*i/n), R*math.sin(2*math.pi*turns*i/n), -L/2+L*i/n)) for i in range(n+1)], r, False)
def gearpts(z, mo, sh=0.):
    P = []; rf, ra = mo*z/2-1.2*mo, mo*z/2+mo
    for i in range(z):
        for f, r in ((-.27, rf), (-.23, rf), (-.115, ra), (.115, ra), (.23, rf), (.27, rf)):
            a = 2*math.pi*(i+f+sh)/z; P.append((r*math.cos(a), r*math.sin(a)))
    return P
def profile(pid, a, b, s=.2, m=ALU, w=1):
    """鋁擠型：四面 T 溝"""
    h, g, d = s/2, s*.11, s*.16
    side = [(-h, -h), (-g, -h), (-g, -h+d), (g, -h+d), (g, -h)]; P = []
    for k in range(4):
        c, sn = [(1, 0), (0, 1), (-1, 0), (0, -1)][k]
        P += [(x*c-y*sn, x*sn+y*c) for x, y in side]
    return poly(pid, m, P, a, b, .008)
def bolts(pid, pts, ax=(0, -1, 0), r=.028, m=STEEL):
    ax = Vector(ax)
    for p in pts:
        p = Vector(p); cyl(pid, m, p, p+ax*.03, r, bev=.006, n=24); cyl(pid, BLACK, p+ax*.031, p+ax*.0315, r*.5, bev=0, n=6)
def lblock(pid, m, *a, **k): return box(pid, m, *a, **k)

# ---------- 環境：檯面、下架 ----------
YF, YB, XL, XR, TOP = -1.15, 1.15, -4.6, 4.75, 4.75
T = 1.5
box(None, WHITE, XL-.25, XR+.25, YF-.12, YB+.12, T-.13, T, .025)
for x in (XL, XR):
    for y in (YF, YB):
        profile(None, (x, y, .16), (x, y, T-.13), .2); cyl(None, BLACK, (x, y, .0), (x, y, .05), .12); cyl(None, STEEL, (x, y, .05), (x, y, .17), .035)
for y in (YF, YB): profile(None, (XL+.1, y, .3), (XR-.1, y, .3), .16)
for x in (XL, XR): profile(None, (x, YF+.1, .3), (x, YB-.1, .3), .16)
box(None, GREY, XL+.1, XR-.1, YF+.02, YB-.08, .385, .42, .008)
SH = .42  # 下層板面

# 26 機架
b = 'beam'
for x in (XL, XR):
    for y in (YF, YB): profile(b, (x, y, T), (x, y, TOP-.1), .2)
    profile(b, (x, YF-.1, TOP), (x, YB+.1, TOP), .2)
for y in (YF, YB): profile(b, (XL+.1, y, TOP), (XR-.1, y, TOP), .2)
for x, s in ((XL, 1), (XR, -1)):
    for y in (YB, YF):
        box(b, ALUD, x+s*.1, x+s*.13, y-.08, y+.08, TOP-.34, TOP-.1, .008); box(b, ALUD, x+s*.1, x+s*.34, y-.08, y+.08, TOP-.13, TOP-.1, .008)
profile(b, (XL+.1, .25, TOP), (XR-.1, .25, TOP), .2)

# 15 輸送帶
c = 'conveyor'; cx0, cx1, cz, cy, cw = -6.15, -3.35, 2.02, -.1, .42
n = 40; r = .15
P = [(cx0+r*math.cos(math.pi/2+math.pi*i/n), r*math.sin(math.pi/2+math.pi*i/n)) for i in range(n+1)] + [(cx1+r*math.cos(-math.pi/2+math.pi*i/n), r*math.sin(-math.pi/2+math.pi*i/n)) for i in range(n+1)]
def xz(pid, m, pts, y0, y1, z, bev=0):
    bm = bmesh.new(); A = [bm.verts.new((x, y0, z+w)) for x, w in pts]; B = [bm.verts.new((x, y1, z+w)) for x, w in pts]
    bm.faces.new(A); bm.faces.new(B); k = len(pts)
    for i in range(k): bm.faces.new((A[i], A[(i+1) % k], B[(i+1) % k], B[i]))
    return frombm(bm, pid, m, bev)
xz(c, BLACK, P, cy-cw+.05, cy+cw-.05, cz, .01)
for y in (cy-cw, cy+cw-.05): box(c, ALU, cx0+.04, cx1-.04, y, y+.05, cz-.12, cz+.10, .01)
for x in (cx0, cx1): cyl(c, STEEL, (x, cy-cw-.03, cz), (x, cy+cw+.03, cz), .06)
bolts(c, [(cx0+.5+.45*i, cy-cw, cz) for i in range(5)])
for x in (cx0+.55,):
    for y in (cy-cw+.05, cy+cw-.05): profile(c, (x, y, .03), (x, y, cz-.12), .12); cyl(c, BLACK, (x, y, 0), (x, y, .035), .1)
box(c, ALUD, -3.9, -3.7, cy-.3, cy+.3, T, cz-.12, .01)
box(c, DARK, cx0+.7, cx0+1.1, cy-.18, cy+.18, cz-.5, cz-.17); cyl(c, ALUD, (cx0+1.1, cy, cz-.34), (cx0+1.35, cy, cz-.34), .12)
for x in (-5.55, -4.85): box(None, COP, x-.17, x+.17, cy-.17, cy+.17, cz+.155, cz+.33, .02)
# 30 相機
v = 'vision'; vx = -4.1
box(None, COP, vx-.17, vx+.17, cy-.17, cy+.17, cz+.155, cz+.33, .02)
box(v, ALUD, vx-.4, vx+.05, cy+.16, cy+.22, 3.52, 3.62, .006); profile(v, (XL+.1, cy+.28, 3.57), (vx+.12, cy+.28, 3.57), .12)
box(v, DARK, vx-.16, vx+.16, cy-.16, cy+.16, 3.32, 3.78, .02); cyl(v, BLACK, (vx, cy, 3.32), (vx, cy, 3.02), .125); ring(v, STEEL, (vx, cy, 3.2), (vx, cy, 3.17), .135, .1); cyl(v, SCR, (vx, cy, 3.021), (vx, cy, 3.018), .09)
ring(v, WHITE, (vx, cy, 2.92), (vx, cy, 2.84), .27, .15, .01); cyl(v, BEAM, (vx, cy, 2.83), (vx, cy, cz+.335), .14, .25, bev=0)
for a in (-.24, .24): cyl(v, STEEL, (vx+a, cy+.0, 2.92), (vx+a, cy+.0, 3.4), .012); box(v, DARK, vx+min(a, 0), vx+max(a, 0), cy-.03, cy+.03, 3.4, 3.44, .004)
tube(v, BLACK, [(vx, cy+.1, 3.78), (vx-.05, cy+.3, 4.1), (vx-.2, YB-.1, 4.3), (XL+.12, YB-.1, 4.5)], .022)

# 4 TOYO 滑台（X 軸）＋11 減速機
t = 'toyo'; ty = .05; tz = 4.36
box(t, ALU, -3.35, -.85, ty-.17, ty+.17, tz-.11, tz+.11, .02); box(t, DARK, -3.3, -.9, ty-.175, ty-.165, tz-.05, tz+.05, .004)
box(t, STEEL, -3.3, -.9, ty-.18, ty-.17, tz-.035, tz+.035, .002)
box(t, WHITE, -.85, -.72, ty-.19, ty+.19, tz-.13, tz+.13, .02)
for x in (-2.9, -1.2): box(t, ALUD, x-.12, x+.12, ty-.1, .3, tz+.11, TOP-.1, .01)
zx = -2.0
box(t, DARK, zx-.27, zx+.27, ty-.30, ty-.18, tz-.16, tz+.16, .02); bolts(t, [(zx+a, ty-.30, tz+b_) for a in (-.2, .2) for b_ in (-.1, .1)])
g = 'gear'
box(g, WHITE, -3.62, -3.35, ty-.19, ty+.19, tz-.17, tz+.17, .02); cyl(g, STEEL, (-3.62, ty, tz), (-3.70, ty, tz), .17); cyl(g, ALUD, (-3.70, ty, tz), (-3.86, ty, tz), .19)
box(g, DARK, -4.33, -3.86, ty-.15, ty+.15, tz-.15, tz+.15, .03); ring(g, STEEL, (-3.485, ty-.19, tz), (-3.485, ty-.22, tz), .12, .06)
cyl(g, BLUE, (-3.485, ty-.19, tz), (-3.485, ty-.21, tz), .058)
# 5 升降軸
l = 'vlift'; ly = ty-.40
box(l, ALU, zx-.15, zx+.15, ly-.10, ly+.10, 3.05, 4.62, .02); box(l, STEEL, zx-.04, zx+.04, ly-.112, ly-.10, 3.1, 4.55, .003)
for a in (-.105, .105): box(l, STEEL, zx+a-.018, zx+a+.018, ly-.125, ly-.1, 3.1, 4.55, .004)
box(l, DARK, zx-.13, zx+.13, ly-.13, ly+.13, 4.62, 5.12, .025); cyl(l, BLACK, (zx, ly, 5.12), (zx, ly, 5.15), .05)
box(l, DARK, zx-.21, zx+.21, ly-.22, ly-.126, 3.22, 3.6, .015); bolts(l, [(zx+a, ly-.22, 3.41+b_) for a in (-.15, .15) for b_ in (-.12, .12)])
box(l, ALUD, zx-.09, zx+.09, ly-.32, ly-.22, 2.86, 3.52, .01); 
# 17 吸盤
q = 'vac'; qz = 2.84; qy = ly-.2
box(q, ALU, zx-.55, zx+.55, qy-.09, qy+.05, qz-.04, qz+.03, .012)
for a in (-.42, .42):
    cyl(q, STEEL, (zx+a, qy-.02, qz+.14), (zx+a, qy-.02, qz-.16), .03); cyl(q, BRASS, (zx+a, qy-.02, qz+.14), (zx+a, qy-.02, qz+.2), .035, n=6, bev=.004)
    for i, (z0, r1, r2) in enumerate(((qz-.15, .06, .10), (qz-.19, .085, .12), (qz-.23, .10, .15))): cyl(q, RUB, (zx+a, qy-.02, z0), (zx+a, qy-.02, z0-.045), r1, r2, bev=.004)
box(None, COP, zx-.62, zx+.62, qy-.34, qy+.32, qz-.35, qz-.278, .012)
# 16 真空產生器
e = 'vac-gen'
box(e, WHITE, zx+.32, zx+.78, ly-.2, ly+.02, 3.36, 3.62, .02); box(e, BLUE, zx+.32, zx+.78, ly-.203, ly-.198, 3.36, 3.41, .001); box(e, BLACK, zx+.40, zx+.60, ly-.206, ly-.2, 3.45, 3.57, .004); box(e, SCR, zx+.42, zx+.58, ly-.21, ly-.206, 3.47, 3.55, .001)
box(e, ALUD, zx+.2, zx+.34, ly-.15, ly-.05, 3.45, 3.53, .006); cyl(e, BLACK, (zx+.78, ly-.09, 3.49), (zx+.95, ly-.09, 3.49), .055)
cyl(e, BLUE, (zx+.55, ly-.09, 3.36), (zx+.55, ly-.09, 3.3), .035)
tube(e, BLUE, [(zx+.55, ly-.09, 3.3), (zx+.55, ly-.1, 3.12), (zx+.47, qy-.02, 3.12), (zx+.42, qy-.02, 3.04)], .02)
# 28 治具與定位銷
p = 'pin'; px0, px1 = zx-.72, zx+.72; py0, py1 = qy-.42, qy+.42
box(p, ALU, px0, px1, py0, py1, T, T+.16, .02); box(p, DARK, px0+.12, px1-.12, py0+.08, py1-.08, T+.16, T+.32, .015)
for a, y in ((-.42, py0+.2), (.42, py1-.2), (.42, py0+.2), (-.42, py1-.2)):
    cyl(p, STEEL, (zx+a, y, T+.32), (zx+a, y, T+.62), .055); cyl(p, STEEL, (zx+a, y, T+.62), (zx+a, y, T+.72), .055, .02)
    cyl(p, BRASS, (zx+a, y, T+.32), (zx+a, y, T+.36), .09)
bolts(p, [(px0+.06, y, T+.16) for y in (py0+.08, py1-.08)]+[(px1-.06, y, T+.16) for y in (py0+.08, py1-.08)], (0, 0, 1))

# 24 壓入站
s = 'press'; sx = -.15; sy = -.1
box(s, GREY, sx-.52, sx+.52, sy-.48, sy+.48, T, T+.34, .025); box(s, ALU, sx-.5, sx+.5, sy-.46, sy+.46, T+.34, T+.42, .015)
box(s, WHITE, sx-.55, sx+.55, sy-.46, sy+.46, 3.42, 3.58, .025)
for a in (-.42, .42):
    for y in (sy-.35, sy+.35): cyl(s, STEEL, (sx+a, y, T+.42), (sx+a, y, 3.42), .05); cyl(s, DARK, (sx+a, y, 3.58), (sx+a, y, 3.63), .075, n=6, bev=.008)
box(s, DARK, sx-.52, sx+.52, sy-.44, sy+.44, 2.46, 2.58, .02)
for a in (-.42, .42): cyl(s, BRASS, (sx+a, sy-.35, 2.40), (sx+a, sy-.35, 2.64), .08)
# 20 氣壓缸（透明缸筒）、19 O-ring、18 彈簧、27 配合
k = 'cylinder'
for z0, z1 in ((3.58, 3.74), (4.28, 4.44)): box(k, DARK, sx-.24, sx+.24, sy-.24, sy+.24, z0, z1, .02)
ring(k, GLASS, (sx, sy, 3.74), (sx, sy, 4.28), .205, .185, .002)
for a in (-.2, .2):
    for y in (-.2, .2): cyl(k, STEEL, (sx+a, sy+y, 3.74), (sx+a, sy+y, 4.28), .02)
cyl(k, ALU, (sx, sy, 3.94), (sx, sy, 4.00), .178, bev=.004); cyl(k, ALU, (sx, sy, 4.075), (sx, sy, 4.13), .178, bev=.004)
cyl(k, STEEL, (sx, sy, 3.0), (sx, sy, 3.96), .055)
for z in (3.66, 4.36): cyl(k, BRASS, (sx-.24, sy-.05, z), (sx-.30, sy-.05, z), .045, n=6, bev=.004); cyl(k, BLACK, (sx-.3, sy-.05, z), (sx-.4, sy-.05, z), .04)
tube(k, BLUE, [(sx-.4, sy-.05, 3.66), (sx-.58, sy, 3.72), (sx-.66, sy+.4, 4.2), (sx-.6, .3, 4.62)], .022); tube(k, BLUE, [(sx-.4, sy-.05, 4.36), (sx-.52, sy+.05, 4.42), (sx-.52, .3, 4.62)], .022)
cyl('oring', AMBL, (sx, sy, 4.0), (sx, sy, 4.075), .15); torus('oring', AMBL, (sx, sy, 4.038), (0, 0, 1), .160, .032)
helix('spring', STEEL, (sx, sy, 2.62), (sx, sy, 3.24), .15, .024, 6); cyl('spring', DARK, (sx, sy, 3.24), (sx, sy, 3.3), .2); cyl('spring', ALUD, (sx, sy, 2.58), (sx, sy, 2.61), .2)
f = 'fits'
cyl(f, STEEL, (sx, sy, 2.46), (sx, sy, 2.14), .12); cyl(f, STEEL, (sx, sy, 2.14), (sx, sy, 2.10), .12, .10); 
ring(f, BRASS, (sx, sy, T+.42), (sx, sy, 2.02), .24, .124, .01); ring(f, ALUD, (sx, sy, T+.42), (sx, sy, T+.5), .33, .235, .008)

# 6 SCARA 手臂
a6 = 'epson'; rx, ry = .95, .42
box(a6, GREY, rx-.3, rx+.3, ry-.3, ry+.3, T, T+.06, .012); box(a6, WHITE, rx-.22, rx+.22, ry-.22, ry+.24, T+.06, 2.95, .07); cyl(a6, WHITE, (rx, ry, 2.95), (rx, ry, 3.06), .23); cyl(a6, DARK, (rx, ry, 3.06), (rx, ry, 3.09), .19)
def link(p0, p1, r0, r1, z0, z1, m):
    d = Vector((p1[0]-p0[0], p1[1]-p0[1])); A = math.atan2(d.y, d.x); L = d.length; b_ = math.asin((r0-r1)/L) if L else 0; P = []
    for i in range(33): t_ = A+math.pi/2-b_+(math.pi+2*b_)*i/32; P.append((p0[0]+r0*math.cos(t_), p0[1]+r0*math.sin(t_)))
    for i in range(33): t_ = A-math.pi/2+b_+(math.pi-2*b_)*i/32; P.append((p1[0]+r1*math.cos(t_), p1[1]+r1*math.sin(t_)))
    bm = bmesh.new(); X = [bm.verts.new((x, y, z0)) for x, y in P]; Y = [bm.verts.new((x, y, z1)) for x, y in P]; bm.faces.new(X); bm.faces.new(Y)
    for i in range(len(P)): bm.faces.new((X[i], X[(i+1) % len(P)], Y[(i+1) % len(P)], Y[i]))
    return frombm(bm, a6, m, .03)
j2 = (1.42, -.12); j3 = (2.02, -.2)
link((rx, ry), j2, .23, .2, 3.09, 3.27, WHITE); cyl(a6, DARK, (*j2, 3.27), (*j2, 3.30), .17); link(j2, j3, .21, .16, 3.30, 3.46, WHITE)
box(a6, WHITE, j2[0]-.12, j3[0]+.02, j2[1]-.17, j2[1]+.1, 3.44, 3.78, .06)
cyl(a6, STEEL, (*j3, 2.72), (*j3, 3.98), .05); cyl(a6, DARK, (*j3, 3.46), (*j3, 3.52), .1)
tube(a6, BLACK, [(rx, ry+.1, 3.05), (rx, ry+.2, 3.7), (rx+.25, ry, 4.05), (j2[0]+.05, j2[1], 3.78)], .035)
# 22 夾爪
gr = 'gripper'
cyl(gr, ALUD, (*j3, 2.66), (*j3, 2.74), .12); box(gr, DARK, j3[0]-.19, j3[0]+.19, j3[1]-.12, j3[1]+.12, 2.44, 2.66, .02); box(gr, STEEL, j3[0]-.19, j3[0]+.19, j3[1]-.05, j3[1]+.05, 2.41, 2.44, .004)
for a in (-1, 1): box(gr, ALU, j3[0]+a*.13-.035, j3[0]+a*.13+.035, j3[1]-.07, j3[1]+.07, 2.14, 2.42, .01)
box(None, COP, j3[0]-.095, j3[0]+.095, j3[1]-.095, j3[1]+.095, 2.1, 2.3, .012)
# 14 分割器
i_ = 'indexer'; ix, iy = 2.5, -.25
box(i_, GREY, ix-.36, ix+.36, iy-.32, iy+.36, T, T+.28, .03); cyl(i_, STEEL, (ix, iy, T+.28), (ix, iy, T+.34), .24); cyl(i_, ALU, (ix, iy, T+.34), (ix, iy, T+.41), .72, bev=.014); cyl(i_, DARK, (ix, iy, T+.41), (ix, iy, T+.47), .2); ring(i_, STEEL, (ix, iy, T+.47), (ix, iy, T+.49), .16, .08)
box(i_, DARK, ix+.36, ix+.62, iy-.1, iy+.16, T+.02, T+.26, .02)
for n_ in range(8):
    A = 2*math.pi*(n_+.5)/8; x, y = ix+.53*math.cos(A), iy+.53*math.sin(A)
    cyl(i_, DARK, (x, y, T+.41), (x, y, T+.45), .13); cyl(None, COP, (x, y, T+.45), (x, y, T+.56), .095)
# 25 電起、23 螺絲
d = 'screwer'; A = 2*math.pi*6.5/8; dx, dy = ix+.53*math.cos(A), iy+.53*math.sin(A)
box(d, ALU, dx-.10, dx+.10, dy+.13, dy+.19, 2.9, 4.0, .01); box(d, ALUD, dx-.13, dx+.13, dy+.19, .30, 3.75, 3.95, .012); profile(d, (dx, .25, 3.9), (dx, .25, TOP-.1), .16)
cyl(d, WHITE, (dx, dy, 3.3), (dx, dy, 3.95), .115); cyl(d, BLUE, (dx, dy, 3.3), (dx, dy, 3.22), .118); cyl(d, DARK, (dx, dy, 3.22), (dx, dy, 2.98), .10, .075); cyl(d, STEEL, (dx, dy, 2.98), (dx, dy, 2.62), .03, n=6, bev=.003); cyl(d, DARK, (dx, dy, 3.95), (dx, dy, 4.0), .08)
for z in (3.4, 3.85): ring(d, DARK, (dx, dy, z-.035), (dx, dy, z+.035), .135, .11)
tube(d, BLACK, [(dx, dy, 4.0), (dx+.02, dy+.1, 4.3), (dx+.2, .1, 4.62)], .025)
bz = 2.62
cyl('bolt', BRASS, (dx, dy, bz), (dx, dy, bz-.07), .085, bev=.012); cyl('bolt', BRASS, (dx, dy, bz-.07), (dx, dy, bz-.36), .036); helix('bolt', BRASS, (dx, dy, bz-.09), (dx, dy, bz-.36), .038, .011, 8)
# 3 三住滑台、1 點膠閥、2 點膠平台
m3 = 'slide'; mz = 4.36; my = .02; mx = 3.85
box(m3, ALU, 3.05, 4.55, my-.13, my+.13, mz-.10, mz+.02, .015)
for y in (-.08, .08): box(m3, STEEL, 3.07, 4.53, my+y-.02, my+y+.02, mz-.13, mz-.1, .003)
box(m3, STEEL, 3.07, 4.53, my-.142, my-.13, mz-.065, mz-.015, .002); box(m3, BLUE, 3.05, 3.13, my-.15, my+.15, mz-.14, mz+.04, .012); box(m3, BLUE, 4.47, 4.55, my-.15, my+.15, mz-.14, mz+.04, .012)
box(m3, DARK, mx-.2, mx+.2, my-.24, my+.14, mz-.26, mz-.13, .015)
for x in (3.3, 4.3): box(m3, ALUD, x-.1, x+.1, my-.05, .3, mz+.02, TOP-.1, .01)
o1 = 'adp-disp'; vy = my-.34
box(o1, ALU, mx-.11, mx+.11, vy+.13, vy+.19, 3.0, 4.2, .01)
cyl(o1, GLASS, (mx, vy, 3.42), (mx, vy, 4.05), .105, bev=.004); cyl(o1, AMB, (mx, vy, 3.43), (mx, vy, 3.86), .088, bev=.004); cyl(o1, WHITE, (mx, vy, 4.05), (mx, vy, 4.11), .125); cyl(o1, WHITE, (mx, vy, 3.86), (mx, vy, 3.90), .09)
box(o1, DARK, mx-.12, mx+.12, vy-.11, vy+.13, 3.05, 3.4, .02); cyl(o1, STEEL, (mx, vy, 3.05), (mx, vy, 2.93), .06, .03); cyl(o1, STEEL, (mx, vy, 2.93), (mx, vy, 2.62), .012)
tube(o1, BLUE, [(mx, vy, 4.11), (mx+.03, vy, 4.35), (mx+.3, vy+.15, 4.4), (mx+.45, .2, 4.62)], .02)
o2 = 'disp-plat'
box(o2, WHITE, mx-.62, mx+.55, vy-.5, vy+.62, T, T+.2, .03); box(o2, ALU, mx-.5, mx-.32, vy-.42, vy+.55, T+.2, T+.28, .008); box(o2, ALU, mx+.28, mx+.46, vy-.42, vy+.55, T+.2, T+.28, .008)
box(o2, DARK, mx-.55, mx+.5, vy-.34, vy+.36, T+.28, T+.36, .012); box(o2, SCR, mx-.55, mx-.33, vy-.503, vy-.5, T+.06, T+.15, .001); cyl(o2, GRN, (mx+.35, vy-.5, T+.1), (mx+.35, vy-.52, T+.1), .035)
box(None, PCB, mx-.36, mx+.34, vy-.25, vy+.25, T+.36, T+.385, .004)
for x, y in ((-.18, .1), (.05, .13), (.2, -.12)): box(None, BLACK, mx+x-.06, mx+x+.06, vy+y-.05, vy+y+.05, T+.385, T+.42, .004)
tube(o2, AMB, [(mx-.27, vy-.18, T+.395), (mx-.1, vy-.19, T+.395), (mx+.0, vy-.1, T+.395), (mx, vy, T+.395)], .018)

# 29 光柵（一對）、31 三色燈、32 換算器
z9 = 'safety'
for y in (YF-.0, YB+.0):
    x = XR+.55
    box(z9, YEL, x-.09, x+.09, y-.09, y+.09, .5, 4.1, .015); box(z9, BLACK, x-.095, x-.088, y-.035, y+.035, .7, 3.95, .001); box(z9, BLACK, x-.035, x+.035, y-.095, y-.088, .7, 3.95, .001)
    box(z9, DARK, x-.1, x+.1, y-.1, y+.1, .42, .5, .01); box(z9, DARK, x-.1, x+.1, y-.1, y+.1, 4.1, 4.18, .01); profile(z9, (x, y, .03), (x, y, .42), .14); cyl(z9, DARK, (x, y, 0), (x, y, .035), .2)
    cyl(z9, GRN, (x, y-.095, 3.88), (x, y-.105, 3.88), .02)
    for q_ in range(14): cyl(z9, RED, (x, y-.0955, .9+.2*q_), (x, y-.099, .9+.2*q_), .012, n=16, bev=0)
w_ = 'takt'; tx, tyy = 4.35, YF
cyl(w_, STEEL, (tx, tyy, TOP+.1), (tx, tyy, TOP+.32), .03); cyl(w_, DARK, (tx, tyy, TOP+.1), (tx, tyy, TOP+.13), .09); cyl(w_, DARK, (tx, tyy, TOP+.32), (tx, tyy, TOP+.38), .105)
for n_, mm in enumerate((GRN, AMBL, RED)): cyl(w_, mm, (tx, tyy, TOP+.385+.17*n_), (tx, tyy, TOP+.545+.17*n_), .10)
cyl(w_, DARK, (tx, tyy, TOP+.9), (tx, tyy, TOP+.93), .105)
u = 'units'; ux, uy = 6.25, -.75; R = Matrix.Translation((ux, uy, 2.35)) @ Matrix.Rotation(math.radians(-14), 4, 'X') 
profile(u, (ux, uy+.12, .05), (ux, uy+.12, 2.2), .13); box(u, DARK, ux-.35, ux+.35, uy-.2, uy+.45, 0, .05, .015)
box(u, DARK, -.44, .44, -.05, .05, -.62, .62, .04, R); box(u, SCR, -.36, .36, -.056, -.05, .16, .52, .004, R)
for a in range(4):
    for b_ in range(4): box(u, BLUE if (a == 3 and b_ == 0) else WHITE, -.35+.18*a, -.35+.18*a+.15, -.075, -.05, -.54+.155*b_, -.54+.155*b_+.12, .012, R)

# ---------- 下層：傳動展示 ----------
uy = -.55
mo = 'motor'; z0 = SH+.38
box(mo, DARK, -4.15, -3.5, uy-.2, uy+.2, z0-.2, z0+.2, .035); box(mo, BLACK, -4.42, -4.15, uy-.17, uy+.17, z0-.17, z0+.17, .03); box(mo, ALU, -3.5, -3.42, uy-.22, uy+.22, z0-.22, z0+.22, .015); cyl(mo, STEEL, (-3.42, uy, z0), (-3.28, uy, z0), .05)
box(mo, DARK, -4.05, -3.85, uy-.08, uy+.08, z0+.2, z0+.28, .012); box(mo, ALUD, -3.52, -3.40, uy-.24, uy+.24, SH, z0-.2, .01); box(mo, WHITE, -4.0, -3.65, uy-.204, uy-.2, z0-.06, z0+.08, .001)
dr = 'drive'
cyl(dr, ALU, (-3.34, uy, z0), (-3.12, uy, z0), .11); ring(dr, DARK, (-3.24, uy, z0), (-3.21, uy, z0), .113, .1)
for x in (-3.02, -.72): box(dr, DARK, x-.07, x+.07, uy-.2, uy+.2, SH+.02, z0+.18, .015); bolts(dr, [(x, uy-.2, z0+.1), (x, uy-.2, SH+.12)])
cyl(dr, STEEL, (-3.12, uy, z0), (-.6, uy, z0), .06); helix(dr, STEEL, (-2.94, uy, z0), (-.8, uy, z0), .066, .018, 24)
for y in (-.32, .32): box(dr, STEEL, -3.05, -.65, uy+y-.045, uy+y+.045, SH+.02, SH+.12, .01)
box(dr, ALU, -3.15, -.58, uy-.42, uy+.42, SH, SH+.03, .006)
for y in (-.32, .32):
    for x in (-2.15, -1.65): box(dr, DARK, x-.17, x+.17, uy+y-.09, uy+y+.09, SH+.06, SH+.23, .012); box(dr, BLUE, x-.18, x-.165, uy+y-.085, uy+y+.085, SH+.08, SH+.22, .004)
cyl(dr, BRASS, (-2.12, uy, z0), (-1.68, uy, z0), .14); box(dr, ALU, -2.36, -1.44, uy-.43, uy+.43, SH+.56, SH+.64, .012)
for x in (-2.3, -1.5): box(dr, ALUD, x-.05, x+.05, uy-.4, uy+.4, SH+.23, SH+.56, .008)
bolts(dr, [(x, uy+y, SH+.64) for x in (-2.24, -1.9, -1.56) for y in (-.3, .3)], (0, 0, 1), .032)
yf = uy-.12
be = 'bearing'; bx = -.02; bzc = SH+.43
box(be, GREY, bx-.36, bx+.36, yf, yf+.16, SH, SH+.05, .01); ring(be, STEEL, (bx, yf-.06, bzc), (bx, yf+.12, bzc), .37, .285, .012); ring(be, STEEL, (bx, yf-.06, bzc), (bx, yf+.12, bzc), .20, .125, .012); ring(be, DARK, (bx, yf-.0, bzc), (bx, yf+.08, bzc), .29, .195, 0)
for n_ in range(10): A = 2*math.pi*n_/10; ball(be, STEEL, (bx+.243*math.cos(A), yf-.005, bzc+.243*math.sin(A)), .062)
bl = 'belt'; p1, p2, r1, r2 = .82, 1.55, .15, .25; bzz = SH+.45
box(bl, ALU, .55, 1.88, yf+.17, yf+.22, SH, SH+.76, .015)
def pulley(x, r, z): poly(bl, ALU, gearpts(z, 2*r/z*.94), (x, yf-.05, bzz), (x, yf+.13, bzz), .0); ring(bl, ALUD, (x, yf+.12, bzz), (x, yf+.14, bzz), r+.04, .03); cyl(bl, STEEL, (x, yf-.12, bzz), (x, yf+.2, bzz), .045); ring(bl, DARK, (x, yf-.07, bzz), (x, yf-.045, bzz), r*.55, .045)
pulley(p1, r1, 18); pulley(p2, r2, 30)
D = p2-p1; ba = math.asin((r2-r1)/D); Rr = (r1+.012, r2+.012); outp, inp = [], []
def loop(e_):
    L = []
    for i in range(41): A = math.pi/2+ba+(math.pi-2*ba)*i/40; L.append((p1+(Rr[0]+e_)*math.cos(A), (Rr[0]+e_)*math.sin(A)))
    for i in range(41): A = -math.pi/2-ba+(math.pi+2*ba)*i/40; L.append((p2+(Rr[1]+e_)*math.cos(A), (Rr[1]+e_)*math.sin(A)))
    return L
O, I = loop(.035), loop(0); bm = bmesh.new()
V = [[bm.verts.new((x, y, bzz+z)) for x, z in L] for y in (yf-.04, yf+.115) for L in (O, I)]; kk = len(O)
for i in range(kk):
    j = (i+1) % kk
    for a, b_ in ((0, 1), (2, 3), (0, 2), (1, 3)): bm.faces.new((V[a][i], V[a][j], V[b_][j], V[b_][i]))
frombm(bm, bl, BLACK)
sp = 'spur'; gm = .036; z1, z2 = 12, 20; gx = 2.24; gd = gm*(z1+z2)/2
box(sp, DARK, 1.98, 3.02, yf+.17, yf+.22, SH, SH+.86, .015)
def gwheel(pid, x, z, zc, sh, m, hub): poly(pid, m, gearpts(z, gm, sh), (x, yf+.1, zc), (x, yf-.05, zc), .003); cyl(pid, STEEL, (x, yf-.1, zc), (x, yf+.2, zc), .05); ring(pid, DARK, (x, yf-.075, zc), (x, yf-.045, zc), hub, .05)
gwheel(sp, gx, z1, SH+.42, .5, BRASS, .1); gwheel(sp, gx+gd, z2, SH+.42, 0, STEEL, .16)
ra = 'rack'; rx0, rx1 = 3.2, 4.04; rz = SH+.26
gwheel(ra, 3.62, 14, rz+gm*7+.0, .25, STEEL, .12)
pit = math.pi*gm; nT = int((rx1-rx0)/pit); P = [(rx0, -.14), (rx0, -1.2*gm)]
for i in range(nT):
    c0 = 3.62+(i-nT//2)*pit; P += [(c0-.27*pit, -1.2*gm), (c0-.115*pit, gm*.9), (c0+.115*pit, gm*.9), (c0+.27*pit, -1.2*gm)]
P += [(rx1, -1.2*gm), (rx1, -.14)]; xz(ra, STEEL, P, yf-.05, yf+.1, rz); box(ra, GREY, rx0-.02, rx1+.02, yf-.1, yf+.2, SH, rz-.14, .01)
box(ra, DARK, 3.2, 4.04, yf+.17, yf+.22, SH, SH+.8, .015)
mi = 'misumi'; m0, m1 = 4.12, 4.58; my0 = yf-.12
box(mi, WHITE, m0, m1, my0, yf+.24, SH, SH+.08, .012); box(mi, BLUE, m0, m1, yf+.2, yf+.24, SH+.08, SH+.72, .01)
cyl(mi, STEEL, (m0+.09, my0+.1, SH+.08), (m0+.09, my0+.1, SH+.55), .035); ring(mi, ALU, (m0+.09, my0+.1, SH+.28), (m0+.09, my0+.1, SH+.38), .075, .035); helix(mi, STEEL, (m0+.25, my0+.1, SH+.08), (m0+.25, my0+.1, SH+.45), .055, .013, 7); cyl(mi, BRASS, (m0+.38, my0+.1, SH+.08), (m0+.38, my0+.1, SH+.36), .05, n=6, bev=.005); cyl(mi, BRASS, (m0+.38, my0+.1, SH+.36), (m0+.38, my0+.1, SH+.5), .025)

# ---------- 地面、燈光、相機 ----------
bm = bmesh.new(); bmesh.ops.create_grid(bm, x_segments=1, y_segments=1, size=40); fl = frombm(bm, None, WHITE); fl.is_shadow_catcher = True; fl.name = 'floor'
wd = bpy.data.worlds.new('w'); S.world = wd; wd.use_nodes = True
nt = wd.node_tree; bg = nt.nodes['Background']; bg.inputs[1].default_value = 1.0
tc = nt.nodes.new('ShaderNodeTexCoord'); sx_ = nt.nodes.new('ShaderNodeSeparateXYZ'); cr = nt.nodes.new('ShaderNodeValToRGB')
nt.links.new(tc.outputs['Generated'], sx_.inputs[0]); nt.links.new(sx_.outputs['Z'], cr.inputs[0]); nt.links.new(cr.outputs[0], bg.inputs[0])
cr.color_ramp.elements[0].color = (.16, .17, .19, 1); cr.color_ramp.elements[1].color = (.62, .66, .72, 1); cr.color_ramp.elements[0].position = .0
def area(loc, to, size, power, col=(1, 1, 1), sy=None):
    L = bpy.data.lights.new('a', 'AREA'); L.energy = power; L.size = size; L.color = col
    if sy: L.shape = 'RECTANGLE'; L.size_y = sy
    o = bpy.data.objects.new('a', L); o.location = loc; o.rotation_euler = (Vector(to)-Vector(loc)).to_track_quat('-Z', 'Y').to_euler(); S.collection.objects.link(o)
area((-7, -8, 10), (0, 0, 2), 5, 1500, (1, .985, .96)); area((9, -6, 6), (0, 0, 2), 4, 420, (.90, .95, 1)); area((0, 7, 9), (0, 0, 2.5), 9, 700, (.95, .97, 1), 2.5); area((0, -9, 1.6), (0, 0, .9), 9, 260, sy=1)
cam = bpy.data.cameras.new('c'); co = bpy.data.objects.new('c', cam); S.collection.objects.link(co); S.camera = co
yaw, el, dist = math.radians(-16), math.radians(13), 34; tgt = Vector((.12, 0, 2.62))
co.location = tgt+Vector((math.sin(yaw)*math.cos(el), -math.cos(yaw)*math.cos(el), math.sin(el)))*dist
co.rotation_euler = (tgt-co.location).to_track_quat('-Z', 'Y').to_euler(); cam.sensor_width = 36; cam.lens = 36*dist/14.0
R_ = S.render; R_.resolution_x, R_.resolution_y, R_.resolution_percentage = W, H, 100
R_.engine = 'CYCLES'; cy_ = S.cycles; cy_.device = 'CPU'; cy_.samples = SPP; cy_.use_denoising = True; cy_.denoiser = 'OPENIMAGEDENOISE'; cy_.max_bounces = 8; cy_.transparent_max_bounces = 12; cy_.sample_clamp_indirect = 6; cy_.use_adaptive_sampling = True; cy_.adaptive_threshold = .015
R_.film_transparent = True; R_.image_settings.file_format = 'PNG'; R_.image_settings.color_mode = 'RGBA'
S.view_settings.view_transform = 'AgX'; S.view_settings.look = 'AgX - Medium High Contrast'; S.view_settings.exposure = .05

# 零件在圖上的位置（取可見面的像素範圍由 id.png 計算）
if 'idonly' not in sys.argv:
    R_.filepath = os.path.join(OUT, 'machine.png'); bpy.ops.render.render(write_still=True)
# ---------- 零件編號圖 ----------
S.view_settings.view_transform = 'Raw'; S.view_settings.look = 'None'; S.view_settings.exposure = 0
bpy.data.objects.remove(fl); objs.remove(fl)
cache = {}
for o in objs:
    n_ = IDS.index(o['pid'])+1 if o['pid'] else 0
    if n_ not in cache:
        m = bpy.data.materials.new('i%d' % n_); m.use_nodes = True; t_ = m.node_tree; t_.nodes.clear(); e_ = t_.nodes.new('ShaderNodeEmission'); u_ = t_.nodes.new('ShaderNodeOutputMaterial'); t_.links.new(e_.outputs[0], u_.inputs[0]); e_.inputs[0].default_value = (n_*7/255,)*3+(1,); cache[n_] = m
    if o['pid'] == 'oring': o.matrix_world = Matrix.Translation((sx, sy, 4.038)) @ Matrix.Diagonal((1.12, 1.12, 1.3, 1)) @ Matrix.Translation((-sx, -sy, -4.038))
    o.data.materials.clear(); o.data.materials.append(cache[n_])
cy_.samples = 1; cy_.use_denoising = False; cy_.use_adaptive_sampling = False; cy_.pixel_filter_type = 'BOX'; cy_.filter_width = .01
R_.film_transparent = False; bg.inputs[1].default_value = 0; R_.image_settings.color_mode = 'BW'; R_.image_settings.color_depth = '8'; R_.dither_intensity = 0
R_.filepath = os.path.join(OUT, 'id.png'); bpy.ops.render.render(write_still=True)
json.dump(IDS, open(os.path.join(OUT, 'ids.json'), 'w'))
