"""
條型荷重計治具 v2：2020 鋁擠型框架 + 可換式半圓托架 + MGN9 浮動荷重計
座標與 index.html 相同：單位 mm，Y 向上，夾爪從 +Z 接近，手指沿 X 水平閉合。
原點：X=0 為夾爪中心線（馬達軸），Z=0 為接觸面（鋼珠所在平面），Y=0 為桌面。

用法：python build_fixture.py [夾爪 gripper_base.stp 路徑（可省略）]
輸出：out/ 下的組立 STEP（含夾爪參考）與每個加工件的單件 STEP
"""
import sys, os, math
import cadquery as cq

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")
os.makedirs(OUT, exist_ok=True)

# ---------------- 參數 ----------------
H = 64.0            # 馬達軸 / 鋼珠接觸點高度（桌面起算）
EXT = 20.0          # 2020 鋁擠型
PLATE_T = 10.0      # 安裝底板厚（M5 圓柱頭沉頭孔深 5.5，底下留 4.5）
PLATE_CB_D, PLATE_CB_H = 9.5, 5.5
Y_PLATE = EXT + PLATE_T          # 底板上表面 = 托架介面 = 30

# 夾爪（anvil-gripper-hw gripper_base.stp 量得）
MOTOR_R = 28.5      # 4310 外徑 Ø57
MOTOR_LEN = 45.0
RING_R = 30.0       # 馬達與本體之間的環，Ø60
BODY_HALF_V = 25.5  # 本體側面（固定面）離馬達軸距離
GRIP_Z0 = 140.0     # 夾爪 STEP 原點（馬達背面）在治具中的 Z 位置，決定指尖接觸點
# 夾爪局部 z_g（0 = 馬達背面，往手指為負）→ 治具 Z = GRIP_Z0 + z_g
Z_RING = (GRIP_Z0 - 46.8, GRIP_Z0 - 44.5)
Z_MOTOR = (GRIP_Z0 - MOTOR_LEN, GRIP_Z0)
Z_BODY_FACE = (GRIP_Z0 - 65.3, GRIP_Z0 - 44.5)
M3_HOLES_X = (-8.0, 0.0, 8.0)
M3_HOLES_Z = GRIP_Z0 - 50.0

# 荷重計（HX711 常見 2/5/10 kg 條型）：上端 2×M5（固定端），下端 2×M4（受力端）
LC_L, LC_W = 80.0, 12.7
LC_HOLE_FROM_END, LC_HOLE_PITCH = 5.0, 15.0      # 受力端（M4）：離端面 5.0，孔距 15
LC_FIX_FROM_END = 5.23                            # 固定端（M5）：離端面 5.23（兩端都是貫穿牙，weight_sensor_2kg.step 量得）
LC_STEP = os.path.join(os.path.dirname(os.path.abspath(__file__)), "weight_sensor_2kg.step")
BALL_D = 8.0
BALL_EXPOSE = 3.0

# MGN9 滑軌 / MGN9C 滑塊（HIWIN 型錄尺寸）
RAIL_W, RAIL_H, RAIL_L = 9.0, 6.5, 200.0   # 常見現貨最短 200
RAIL_P, RAIL_E = 20.0, 10.0                # 孔距、第一孔離端面
RAIL_D, RAIL_CB_D, RAIL_CB_H = 3.5, 6.0, 3.5
BLK_W, BLK_L, BLK_L1, BLK_H_TOTAL, BLK_GAP = 20.0, 28.9, 18.9, 10.0, 2.0
BLK_HOLE_B, BLK_HOLE_C, BLK_THREAD_DEPTH = 15.0, 10.0, 3.0   # B：橫向（Z），C：沿滑軌（X）

# 鋁擠長度都由幾何推出，端面對齊、不外凸
RAIL_END_GAP = 25.0               # 滑軌端面到立柱內側：橫樑下方留給 20 角碼 + 5 間隙
POST_X = RAIL_L / 2 + RAIL_END_GAP + EXT / 2
CROSS_L = 2 * POST_X + EXT        # 前橫桿與立柱外側齊平
BEAM_L = 2 * POST_X - EXT         # 橫樑夾在兩立柱之間
LONG_X = 50.0
POST_TOP_MARGIN = 0.0             # 立柱頂面與橫樑頂面齊平，不外凸
LONG_END_MARGIN = 0.0             # 縱向鋁擠後端與底板後緣齊平，不外凸
BK_W = 36.0                       # 荷重計托架寬（Z 向）

# 2020 槽：開口 6.2，槽口壁厚 1.8；T 型螺帽在槽內深 1.8 到 4.4
SLOT_LIP = 1.8

# ADS1256 8 通道 24bit AD 板（藍板）：外形與孔距由照片推估，做之前請用卡尺確認
# 縱向鋁擠延長件（FDM 列印）：單純一段 2020，用原本的連接件接上
# 實際鋁擠是國標 2020，配 M5 方形螺母：槽內只比螺母寬一點，螺母轉不動才鎖得緊
# （上一版槽內寬 11.6 > 方形螺母對角 11.3，螺母會跟著轉，鎖不住）
LONG_EXT_L = 250.0                    # 延長長度（P1S 床 256，正放躺著印，兩端各留 3 mm 給 brim）
LONG_EXT_TEST_L = 30.0                # 試印片長度：先印這段，確認螺母滑得進去、鎖得住
SQ_NUT_AF, SQ_NUT_T = 8.0, 2.7        # M5 薄方形螺母（DIN 562）；厚的 8 × 4 角會撞到 2020 的斜筋，鋁擠本身也放不進去
SQ_NUT_CLR = 0.15                     # 單邊間隙：槽內寬 8.3 < 螺母斷面對角 8.44，螺母不能沿槽翻起來（列印唇軟，翻起來會被擠出槽口）
PRINT_SLOT_W = 5.6                    # 列印版槽口：M5 螺絲過得去，兩側各留 1.2 mm 給螺母頂
SQ_NUT_VCLR = 0.25                    # 螺母上下間隙（槽內高度 = 螺母厚 + 這個）
SCREW_TIP_DEPTH = 7.0                 # 槽底中間的圓弧溝深（表面起算），螺絲穿過螺母後的尖端不會頂到底
SCREW_GROOVE_R = 2.8                  # 螺絲溝半徑（M5 + 0.3）

ADC_W, ADC_H, ADC_T = 65.0, 45.0, 1.6
ADC_HOLE_DX, ADC_HOLE_DY = 58.0, 38.0
ADC_STANDOFF = 10.0                   # M3×10 母母銅柱：板子和轉接板之間的走線空間
ADC_PLATE_T = 5.0                     # 轉接板（FDM 列印）厚
ADC_PLATE_X = (81.0, 145.0)           # 右緣與立柱外側齊平；左緣避開浮動托架最大行程（背板最右到 X≈80.4）
ADC_PLATE_Y = (0.0, 56.0)
ADC_C = (ADC_PLATE_X[1] - 0.5 - ADC_W / 2, 0.5 + ADC_H / 2)   # 板子中心（X, Y）

# Raspberry Pi Pico（官方 datasheet）：翻面裝，排針朝外直接插杜邦線，不焊洞洞板
PICO_L, PICO_W, PICO_T = 51.0, 21.0, 1.0
PICO_HOLE_DX, PICO_HOLE_DY = 47.0, 11.4     # 4 × Ø2.1
PICO_ROW = 17.78                            # 兩排針中心距
PICO_STANDOFF = 8.0                         # M2×8 母母銅柱；元件面朝轉接板，要讓出 USB 插頭
PICO_PLATE_X = (22.0, 78.0)                 # 在 ADS1256 轉接板左邊，同樣鎖前橫桿 -Z 槽
PICO_PLATE_Y = (0.0, 26.0)                  # 上緣低於浮動托架最低點 Y 46.5
PICO_C = (50.0, 13.0)                       # USB 朝 -X（遠離 AD 板），SPI0（GP16..21）那端靠近 AD 板

# --------- 由參數推出的位置 ---------
# 荷重計托架各段相對荷重計中心 xc 的 X 位置
d_shim = (-7.85, -LC_W / 2)
d_arm = (-28.0, -7.85)
d_back = (-38.0, -28.0)        # 背板厚 10
d_press = (LC_W / 2, LC_W / 2 + 7.0)
ball_r = BALL_D / 2
back_contact = d_back[0] - BALL_EXPOSE
press_contact = d_press[1] + BALL_EXPOSE
XC = -(back_contact + press_contact) / 2          # 讓兩顆鋼珠中點落在 X=0
# 受力端兩孔中點 = 接觸高度
LC_Y0 = H - LC_HOLE_FROM_END - LC_HOLE_PITCH / 2   # 荷重計下端
LC_Y1 = LC_Y0 + LC_L
ARM_Y = (LC_Y1 - 25.0, LC_Y1 + 5.0)               # 固定臂（含上蓋），上面就是滑塊
BLK_FACE_Y = ARM_Y[1]
RAIL_Y0 = BLK_FACE_Y + BLK_H_TOTAL                 # 滑軌安裝面 = 橫樑底面
BEAM_Y = (RAIL_Y0, RAIL_Y0 + EXT)
ARM_XC = XC + (d_arm[0] + d_arm[1]) / 2           # 滑塊中心
POST_L = BEAM_Y[1] + POST_TOP_MARGIN - EXT       # 立柱站在前橫桿上，頂到橫樑頂面
PLATE_Z = (Z_MOTOR[1] - 75, Z_MOTOR[1] + 35)      # 安裝底板 Z 範圍
LONG_L = PLATE_Z[1] + LONG_END_MARGIN - EXT / 2

# 螺絲長度與沉頭深度（讓螺絲吃牙長度剛好、不頂到底）
BLK_SCREW_L = 25.0
BLK_CB_DEPTH = (BLK_FACE_Y + BLK_THREAD_DEPTH - 0.2) - BLK_SCREW_L - ARM_Y[0]
LC_FIX_SCREW_L, LC_FIX_CB = 35.0, 5.5   # 固定端 M5×35，沉頭 Ø9.5 深 5.5，吃牙約 8.9
PRESS_SCREW_L, PRESS_CB = 10.0, 3.2    # 受力端 M4×10 低頭（DIN 7984），沉頭 Ø7.2 深 3.2，吃牙約 6.2
CRADLE_SCREW_L, CRADLE_CB = 8.0, 4.0


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0).translate(
        ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))


def cyl(r, p0, axis, length):
    """axis：'x' 'y' 'z'，從 p0 往正方向延伸 length"""
    d = {"x": (1, 0, 0), "y": (0, 1, 0), "z": (0, 0, 1)}[axis]
    return cq.Workplane("XY").add(cq.Solid.makeCylinder(r, length, cq.Vector(*p0), cq.Vector(*d)))


def sphere(r, c):
    return cq.Workplane("XY").add(cq.Solid.makeSphere(r, cq.Vector(*c), angleDegrees1=-90, angleDegrees2=90))


V = {"+x": (1, 0, 0), "-x": (-1, 0, 0), "+y": (0, 1, 0), "-y": (0, -1, 0), "+z": (0, 0, 1), "-z": (0, 0, -1)}


def place(wp, origin, zdir, xdir):
    """把在局部座標建好的零件（局部 Z = zdir，局部 X = xdir）放到 origin"""
    loc = cq.Location(cq.Plane(cq.Vector(*origin), cq.Vector(*xdir), cq.Vector(*zdir)))
    return cq.Workplane("XY").add([s.moved(loc) for s in wp.vals()])


# ---------------- 標準件（局部座標：承面在 z=0，螺桿往 +z，頭往 -z） ----------------
def _hex(af, h, z0):
    r = af / math.sqrt(3)
    return cq.Workplane("XY").workplane(offset=z0).polygon(6, 2 * r).extrude(h)


def shcs(d, L, head_d=None, head_h=None, af=None):
    """內六角圓柱頭（ISO 4762）；給 head_d/head_h 可當低頭（DIN 7984）"""
    head_d = head_d or 1.5 * d + (0.25 if d == 3 else 0)
    head_h = head_h or d
    af = af or {3: 2.5, 4: 3.0, 5: 4.0}[int(d)]
    head = cq.Workplane("XY").workplane(offset=-head_h).circle(head_d / 2).extrude(head_h).faces("<Z").chamfer(0.3)
    head = head.cut(_hex(af, 0.6 * head_h + 0.5, -head_h - 0.5))
    shank = cq.Workplane("XY").circle(d / 2).extrude(L).faces(">Z").chamfer(0.3)
    return head.union(shank)


def bhcs(d, L):
    """內六角圓頭（ISO 7380）"""
    hd, hh, af = {3: (5.7, 1.65, 2.0), 4: (7.6, 2.2, 2.5), 5: (9.5, 2.75, 3.0)}[int(d)]
    prof = (cq.Workplane("XZ").polyline([(0, 0), (hd / 2, 0), (hd / 2, -0.5), (hd * 0.38, -hh * 0.8), (hd * 0.22, -hh), (0, -hh)])
            .close().revolve(360, (0, 0, 0), (0, -1, 0)))
    head = prof.cut(_hex(af, hh * 0.6 + 0.5, -hh - 0.5))
    shank = cq.Workplane("XY").circle(d / 2).extrude(L).faces(">Z").chamfer(0.3)
    return head.union(shank)


def set_screw(d, L):
    s = cq.Workplane("XY").circle(d / 2).extrude(L).faces(">Z").chamfer(0.3).faces("<Z").chamfer(0.3)
    return s.cut(_hex({3: 1.5, 4: 2.0, 5: 2.5}[int(d)], d * 0.6, -0.01))


def thumb_screw(d, L, hd=16.0, hh=6.0):
    """膠頭手轉螺絲：滾花頭"""
    head = cq.Workplane("XY").workplane(offset=-hh).circle(hd / 2).extrude(hh).edges().fillet(1.0)
    for i in range(18):
        a = 2 * math.pi * i / 18
        head = head.cut(cq.Workplane("XY").add(cq.Solid.makeCylinder(
            0.9, hh + 2, cq.Vector(hd / 2 * math.cos(a), hd / 2 * math.sin(a), -hh - 1))))
    shank = cq.Workplane("XY").circle(d / 2).extrude(L).faces(">Z").chamfer(0.4)
    return head.union(shank)


def hex_nut(d, af, t):
    return _hex(af, t, 0).cut(cq.Workplane("XY").circle(d * 0.42).extrude(t))


def tnut_2020(d):
    """2020 滑入式 T 型螺帽（局部 z = 螺絲方向，x = 沿槽，承面所在的鋁擠表面在 z=0）"""
    prof = (cq.Workplane("YZ").polyline([(-5.0, SLOT_LIP), (5.0, SLOT_LIP), (5.0, 2.8), (3.8, 4.4), (-3.8, 4.4), (-5.0, 2.8)])
            .close().extrude(10.0).translate((-5.0, 0, 0)))
    return prof.cut(cq.Workplane("XY").circle(d * 0.42).extrude(10))


def dowel(d, L):
    return cq.Workplane("XY").circle(d / 2).extrude(L).edges().chamfer(0.4)


# ---------------- 2020 鋁擠型（實際 T 槽斷面） ----------------
def _profile_2020(neck_w=6.2, corner_holes=True, cav=0.0):
    """neck_w：槽口寬；cav：槽內空間單邊放大量（列印版放大，T 型螺帽才滑得過去，槽口壁厚不變）"""
    h = EXT / 2
    p = cq.Workplane("XY").rect(EXT, EXT)
    sk = p.extrude(1)
    for ang in (0, 90, 180, 270):
        neck = box(-neck_w / 2, neck_w / 2, h - SLOT_LIP - 0.01, h + 1, -1, 2)
        a, b, c, o = 5.5 + cav, 3.0 + cav, h - SLOT_LIP, cav
        pocket = (cq.Workplane("XY").polyline([(-a, c), (a, c), (a, h - 3.0 - o), (b, h - 5.5 - o), (b, h - 6.0 - o),
                                               (-b, h - 6.0 - o), (-b, h - 5.5 - o), (-a, h - 3.0 - o)]).close().extrude(3).translate((0, 0, -1)))
        sk = sk.cut(neck.union(pocket).rotate((0, 0, 0), (0, 0, 1), ang))
    sk = sk.cut(cq.Workplane("XY").circle(2.1).extrude(3).translate((0, 0, -1)))
    # 四角的空心孔
    for sx in (-1, 1) if corner_holes else ():
        for sy in (-1, 1):
            sk = sk.cut(cq.Workplane("XY").add(cq.Solid.makeCylinder(1.0, 3, cq.Vector(sx * 7.2, sy * 7.2, -1))))
    return sk.faces("<Z").val()


_PROFILE = _profile_2020()
def _profile_sqnut_print(chamfer=0.2):
    """列印延長件斷面：槽口 PRINT_SLOT_W、槽口壁厚 SLOT_LIP，槽內是剛好放得下方形螺母的方槽
    槽底兩角倒 chamfer（不能大過螺母角）；槽底中間再挖一條圓弧溝給螺絲尖端"""
    h = EXT / 2
    w = SQ_NUT_AF / 2 + SQ_NUT_CLR
    d = SLOT_LIP + SQ_NUT_T + SQ_NUT_VCLR          # 槽底深度（表面起算）
    r = SCREW_GROOVE_R
    sk = cq.Workplane("XY").rect(EXT, EXT).extrude(1)
    for ang in (0, 90, 180, 270):
        neck = box(-PRINT_SLOT_W / 2, PRINT_SLOT_W / 2, h - SLOT_LIP - 0.01, h + 1, -1, 2)
        pocket = (cq.Workplane("XY").polyline([(-w, h - SLOT_LIP), (w, h - SLOT_LIP), (w, h - d + chamfer), (w - chamfer, h - d),
                                               (-w + chamfer, h - d), (-w, h - d + chamfer)]).close().extrude(3).translate((0, 0, -1)))
        yc = h - SCREW_TIP_DEPTH + r
        groove = cq.Workplane("XY").add(cq.Solid.makeCylinder(r, 3, cq.Vector(0, yc, -1)))
        if yc < h - d:                             # 圓心在槽底以下才要補直段
            groove = groove.union(box(-r, r, yc, h - d + 0.01, -1, 2))
        sk = sk.cut(neck.union(pocket).union(groove).rotate((0, 0, 0), (0, 0, 1), ang))
    return sk.faces("<Z").val()


_PROFILE_PRINT = _profile_sqnut_print()


def ext2020(length, axis, cx, cy, cz):
    p = cq.Workplane("XY").add(cq.Solid.extrudeLinear(_PROFILE, cq.Vector(0, 0, length))).translate((0, 0, -length / 2))
    if axis == "x":
        p = p.rotate((0, 0, 0), (0, 1, 0), 90)
    elif axis == "y":
        p = p.rotate((0, 0, 0), (1, 0, 0), -90)
    return p.translate((cx, cy, cz))


# ---------------- 框架連接件 ----------------
HW = {}   # 標準件：名稱 -> 零件清單


def add_hw(name, wp):
    HW.setdefault(name, []).append(wp)


def frame_fastener(bearing, dirn, slot_axis, d=5, L=8, kind="bh"):
    """一組鋁擠固定：螺絲（承面在 bearing，指向 dirn）+ 槽內 T 型螺帽"""
    scr = bhcs(d, L) if kind == "bh" else shcs(d, L)
    add_hw(f"M{d}x{L:g}_{'button' if kind == 'bh' else 'SHCS'}", place(scr, bearing, dirn, slot_axis))


def tnut_at(face_pt, dirn, slot_axis, d=5):
    add_hw(f"Tnut_2020_M{d}", place(tnut_2020(d), face_pt, dirn, slot_axis))


def corner_bracket(origin, a, b):
    """2020 鋁角碼（20×20×20，腳厚 3，兩側加強肋，每腳一孔 Ø5.5）
    origin：內角線中點；a、b：兩腳方向。腳 a 貼在法向為 b 的面上，反之亦然"""
    va, vb = cq.Vector(*V[a]), cq.Vector(*V[b])
    vw = va.cross(vb)
    o = cq.Vector(*origin)
    # 局部：x = a，y = b，z = w
    leg_a = box(0, 20, 0, 3, -10, 10)
    leg_b = box(0, 3, 0, 20, -10, 10)
    rib = cq.Workplane("XY").polyline([(3, 3), (18, 3), (3, 18)]).close().extrude(2.5)
    s = leg_a.union(leg_b).union(rib.translate((0, 0, 7.5))).union(rib.translate((0, 0, -10)))
    s = s.cut(cyl(2.75, (11.5, -1, 0), "y", 5)).cut(cyl(2.75, (-1, 11.5, 0), "x", 5))
    loc = cq.Location(cq.Plane(o, va, vw))   # Plane(xDir=a, normal=w) → 局部 y = w × a = b
    bracket = cq.Workplane("XY").add([v.moved(loc) for v in s.vals()])
    # 兩顆螺絲 + T 型螺帽
    for leg, other in ((va, vb), (vb, va)):
        hole = o + leg * 11.5
        bearing = hole + other * 3
        dirn = (-other.x, -other.y, -other.z)
        frame_fastener(tuple(bearing), dirn, tuple(leg))
        tnut_at(tuple(hole), dirn, tuple(leg))
    return bracket


def frame():
    parts = {}
    parts[f"2020_cross_{CROSS_L:.0f}"] = ext2020(CROSS_L, "x", 0, EXT / 2, 0)
    for s, n in ((-1, "L"), (1, "R")):
        parts[f"2020_long_{LONG_L:.0f}_{n}"] = ext2020(LONG_L, "z", s * LONG_X, EXT / 2, EXT / 2 + LONG_L / 2)
        parts[f"2020_post_{POST_L:g}_{n}"] = ext2020(POST_L, "y", s * POST_X, EXT + POST_L / 2, 0)
    parts[f"2020_beam_{BEAM_L:.0f}"] = ext2020(BEAM_L, "x", 0, (BEAM_Y[0] + BEAM_Y[1]) / 2, 0)
    br = []
    for s in (-1, 1):
        inward = "-x" if s > 0 else "+x"
        # 框架四個內角都用角碼：立柱 ↔ 前橫桿、立柱 ↔ 橫樑（橫樑下方，滑軌兩端外側）
        br.append(corner_bracket((s * (POST_X - EXT / 2), EXT, 0), "+y", inward))
        br.append(corner_bracket((s * (POST_X - EXT / 2), BEAM_Y[0], 0), "-y", inward))
        # 縱向 ↔ 前橫桿：內外兩側角碼
        for side in (-1, 1):
            br.append(corner_bracket((s * LONG_X + side * EXT / 2, EXT / 2, EXT / 2), "+z", "+x" if side > 0 else "-x"))
    parts[f"corner_bracket_2020_x{len(br)}"] = _merge(br)
    return parts


def _merge(wps):
    return cq.Workplane("XY").add([v for w in wps for v in w.vals()])


# ---------------- 加工件 ----------------
def interface_points():
    zc = (Z_RING[0] + Z_MOTOR[1]) / 2 + 3
    return {"screw": [(-36, zc - 16), (36, zc - 16), (-36, zc + 16), (36, zc + 16)],
            "dowel": [(-36, zc), (36, zc)]}


def base_plate_holes():
    z0, z1 = PLATE_Z
    return [(x, z) for x in (-LONG_X, LONG_X) for z in (z0 + 8, z1 - 8)]


def base_plate():
    """安裝底板：固定在兩根縱向鋁擠上，上面有托架的標準介面（4×M5 牙孔 + 2×Ø5 定位銷孔）
    鎖鋁擠的孔是 M5 圓柱頭的平底沉頭孔，螺絲頭低於上表面"""
    z0, z1 = PLATE_Z
    p = box(-60, 60, EXT, Y_PLATE, z0, z1).edges("|Y").fillet(3)
    for x, z in base_plate_holes():
        p = p.cut(cyl(2.75, (x, EXT - 1, z), "y", PLATE_T + 2))
        p = p.cut(cyl(PLATE_CB_D / 2, (x, Y_PLATE - PLATE_CB_H, z), "y", PLATE_CB_H + 1))
    for x, z in interface_points()["screw"]:
        p = p.cut(cyl(2.1, (x, EXT - 1, z), "y", PLATE_T + 2))          # M5 攻牙底孔 Ø4.2
    for x, z in interface_points()["dowel"]:
        p = p.cut(cyl(2.5, (x, EXT - 1, z), "y", PLATE_T + 2))          # Ø5 H7
    return p


# 孔徑與配合（直徑）：CNC 照名目尺寸；FDM 列印的孔會縮小，另外放大
CRADLE_FIT = {
    "cnc":   {"motor": 0.1, "m3": 3.4, "m3_cb": 6.5, "m5": 5.5, "dowel": 5.0},
    "print": {"motor": 0.6, "m3": 3.4, "m3_cb": 7.0, "m5": 5.8, "dowel": 5.2},
}


def cradle(fit="cnc"):
    """半圓托架（可換件）：夾爪側面 3×M3 鎖在平台上，馬達坐在半圓槽裡
    fit="print" 是 FDM 列印版：馬達槽單邊 +0.3、孔放大，外形與介面位置不變"""
    f = CRADLE_FIT[fit]
    zf0 = Z_BODY_FACE[0] - 1
    zt0 = Z_BODY_FACE[1] + 0.5                                      # 本體結束後才開始半圓槽
    z1 = Z_MOTOR[1] + 2
    y_pad = H - BODY_HALF_V
    y_top = H - MOTOR_R * math.cos(math.radians(60))
    c = box(-44, 44, Y_PLATE, y_pad, zf0, zt0)                      # 平台：本體側面貼這裡
    c = c.union(box(-44, 44, Y_PLATE, y_top, zt0, z1))              # 半圓槽段
    c = c.cut(cyl(RING_R + 0.6, (0, H, Z_RING[0] - 0.7), "z", zt0 - Z_RING[0] + 0.7))  # Ø60 環讓位
    c = c.cut(cyl(MOTOR_R + f["motor"] / 2, (0, H, zt0 - 0.1), "z", z1 - zt0 + 1))
    for x in M3_HOLES_X:
        c = c.cut(cyl(f["m3"] / 2, (x, Y_PLATE - 1, M3_HOLES_Z), "y", 20))
        c = c.cut(cyl(f["m3_cb"] / 2, (x, Y_PLATE - 1, M3_HOLES_Z), "y", CRADLE_CB + 1))
    for x, z in interface_points()["screw"]:
        c = c.cut(cyl(f["m5"] / 2, (x, Y_PLATE - 1, z), "y", 40))
    for x, z in interface_points()["dowel"]:
        c = c.cut(cyl(f["dowel"] / 2, (x, Y_PLATE - 1, z), "y", 8.5))      # 盲孔深 7.5，銷露出 7
    return c


def lc_bracket():
    """荷重計托架：背板（鋼珠 A）+ 固定臂，上方直接鎖 MGN9C 滑塊
    背板與固定臂的內角加 R4 圓角，兩側加三角肋；肋在滑塊螺絲外側，六角扳手可從正下方伸入"""
    bx = (XC + d_back[0], XC + d_back[1])
    ax = (XC + d_arm[0], XC + d_arm[1])
    yb0 = LC_Y0 - 5
    hw = BK_W / 2
    b = box(bx[0], bx[1], yb0, ARM_Y[1], -hw, hw).union(box(ax[0], ax[1], ARM_Y[0], ARM_Y[1], -hw, hw))
    # 內角圓角 R4
    rf = 4.0
    b = b.union(box(bx[1], bx[1] + rf, ARM_Y[0] - rf, ARM_Y[0], -hw, hw).cut(
        cyl(rf, (bx[1] + rf, ARM_Y[0] - rf, -hw - 1), "z", BK_W + 2)))
    # 側邊三角肋：沿背板往下 26、沿固定臂 16，厚 5.5
    leg_y, leg_x, t = 26.0, 16.0, 5.5
    for z0 in (-hw, hw - t):
        rib = (cq.Workplane("XY").polyline([(bx[1], ARM_Y[0]), (bx[1] + leg_x, ARM_Y[0]), (bx[1], ARM_Y[0] - leg_y)])
               .close().extrude(t).translate((0, 0, z0)))
        b = b.union(rib)
    # 鋼珠 A 孔
    b = b.cut(cyl(ball_r - 0.05, (bx[0] - 1, H, 0), "x", 1 + ball_r + 1))
    # 固定端 2×M5：從背板外側穿過，沉頭 Ø9.5
    for y in lc_fix_holes_y():
        b = b.cut(cyl(2.75, (bx[0] - 1, y, 0), "x", 40)).cut(cyl(4.75, (bx[0] - 1, y, 0), "x", LC_FIX_CB + 1))
    # 滑塊 4×M3：從固定臂下方穿上，沉頭 Ø6.5
    for x, z in blk_holes():
        b = b.cut(cyl(1.7, (x, ARM_Y[0] - 1, z), "y", 40)).cut(cyl(3.25, (x, ARM_Y[0] - 1, z), "y", BLK_CB_DEPTH + 1))
    # 限位螺絲 M4 牙孔（底孔 Ø3.3）
    b = b.cut(cyl(1.65, (bx[0] - 1, limit_y(), 0), "x", 12))
    return b


def lc_fix_holes_y():
    return [LC_Y1 - LC_FIX_FROM_END - k * LC_HOLE_PITCH for k in range(2)]


def lc_load_holes_y():
    return [LC_Y0 + LC_HOLE_FROM_END + k * LC_HOLE_PITCH for k in range(2)]


def blk_holes():
    return [(ARM_XC + dx, z) for dx in (-BLK_HOLE_C / 2, BLK_HOLE_C / 2) for z in (-BLK_HOLE_B / 2, BLK_HOLE_B / 2)]


def limit_y():
    return LC_Y0 + 3


def press_plate():
    """壓板：只蓋受力端，2×M4 沉頭，鋼珠 B 在兩孔中點"""
    x0, x1 = XC + d_press[0], XC + d_press[1]
    p = box(x0, x1, LC_Y0, LC_Y0 + 20 + 2.5, -8, 8)
    p = p.cut(cyl(ball_r - 0.05, (x1 - 5, H, 0), "x", 6))
    for y in lc_load_holes_y():
        # DIN 7984 低頭 M4（頭 Ø7），沉頭 Ø7.2，避免吃到鋼珠孔
        p = p.cut(cyl(2.25, (x0 - 1, y, 0), "x", 10)).cut(cyl(3.6, (x1 - PRESS_CB, y, 0), "x", 5))
    return p


def stadium(x0, x1, y0, y1, z0, z1):
    """兩端半圓的長孔（沿 X 或 Y 較長的那邊）"""
    return box(x0, x1, y0, y1, z0, z1).edges("|Z").fillet(min(x1 - x0, y1 - y0) / 2 - 0.01)


def long_extension(x_c=LONG_X, length=LONG_EXT_L):
    """縱向鋁擠延長件：接在縱向鋁擠尾端（+Z），左右兩根用同一個零件
    列印：躺著印（一個側面貼床），層線順著長度方向才不會在懸出時從層間斷開"""
    z_end = EXT / 2 + LONG_L
    return cq.Workplane("XY").add(cq.Solid.extrudeLinear(_PROFILE_PRINT, cq.Vector(0, 0, length))).translate((x_c, EXT / 2, z_end))


def adc_mount_pts():
    """轉接板鎖框架：M5 + T 型螺帽。(x, y, 槽方向)：上面那顆在右立柱 -Z 槽，下面那顆在前橫桿 -Z 槽"""
    return [(POST_X, 33.0, (0, 1, 0)), (128.0, EXT / 2, (1, 0, 0))]


def adc_holes():
    return [(ADC_C[0] + sx * ADC_HOLE_DX / 2, ADC_C[1] + sy * ADC_HOLE_DY / 2) for sx in (-1, 1) for sy in (-1, 1)]


ADC_WIN_SPI = (88.0, 102.0, EXT / 2 - 3.25, EXT / 2 + 3.25)     # SPI／電源線進前橫桿槽
ADC_WIN_LC = (POST_X - 3.0, POST_X + 3.0, 47.0, 54.0)          # 荷重計線從立柱槽出來


def adc_plate():
    """ADS1256 轉接板（FDM 列印）：貼在前橫桿與右立柱的 -Z 面（背對夾爪那面）
    板子用 4 根 M3×10 銅柱架高，線在板子後面穿過兩個走線窗進鋁擠槽"""
    z0, z1 = -EXT / 2 - ADC_PLATE_T, -EXT / 2
    p = box(*ADC_PLATE_X, *ADC_PLATE_Y, z0, z1).edges("|Z").fillet(3)
    for x, y, _ in adc_mount_pts():
        p = p.cut(cyl(2.9, (x, y, z0 - 1), "z", ADC_PLATE_T + 2))                  # M5 通孔（列印 Ø5.8）
    for x, y in adc_holes():
        p = p.cut(cyl(1.7, (x, y, z0 - 1), "z", ADC_PLATE_T + 2))                  # M3 Ø3.4
        p = p.cut(cyl(3.5, (x, y, z1 - 3.2), "z", 4.2))                            # 背面沉頭 Ø7.0 深 3.2
    for w in (ADC_WIN_SPI, ADC_WIN_LC):
        p = p.cut(stadium(*w, z0 - 1, z1 + 1))
    return p


def pico_mount_pts():
    """Pico 固定板鎖前橫桿 -Z 槽；兩顆都在走線窗左邊，不擋從 AD 板沿槽過來的線"""
    return [(36.0, EXT / 2, (1, 0, 0)), (56.0, EXT / 2, (1, 0, 0))]


def pico_holes():
    return [(PICO_C[0] + sx * PICO_HOLE_DX / 2, PICO_C[1] + sy * PICO_HOLE_DY / 2) for sx in (-1, 1) for sy in (-1, 1)]


PICO_WIN = (62.0, 70.0, EXT / 2 - 3.25, EXT / 2 + 3.25)          # 槽裡的 SPI／電源線從這裡出來


def pico_plate():
    """Pico 固定板（FDM 列印）：Pico 翻面用 4 根 M2 銅柱架著，可隨時拆下，不用焊"""
    z0, z1 = -EXT / 2 - ADC_PLATE_T, -EXT / 2
    p = box(*PICO_PLATE_X, *PICO_PLATE_Y, z0, z1).edges("|Z").fillet(3)
    for x, y, _ in pico_mount_pts():
        p = p.cut(cyl(2.9, (x, y, z0 - 1), "z", ADC_PLATE_T + 2))
    for x, y in pico_holes():
        p = p.cut(cyl(1.2, (x, y, z0 - 1), "z", ADC_PLATE_T + 2))                  # M2 Ø2.4
        p = p.cut(cyl(2.3, (x, y, z1 - 2.2), "z", 3.2))                            # 背面沉頭 Ø4.6 深 2.2
    return p.cut(stadium(*PICO_WIN, z0 - 1, z1 + 1))


# ---------------- 外購件 ----------------
def load_cell():
    """荷重計：直接讀 weight_sensor_2kg.step（含應變規保護膠與出線）
    原檔：長軸 +Y（M5 端在 y=22.674）、螺孔軸 Z、本體中心 x=-14.8 z=-6.35
    轉到治具：螺孔軸 → X，長軸反向讓 M5 端朝上當固定端，出線側朝 +Z"""
    lc = cq.importers.importStep(LC_STEP).translate((14.8, -22.674, 6.35))
    return lc.rotate((0, 0, 0), (1, 0, 1), 180).translate((XC, LC_Y1, 0))


def shim():
    s = box(XC + d_shim[0], XC + d_shim[1], LC_Y1 - 25, LC_Y1, -LC_W / 2, LC_W / 2)
    for y in lc_fix_holes_y():
        s = s.cut(cyl(2.75, (XC + d_shim[0] - 1, y, 0), "x", 4))
    return s


def balls():
    bxa = XC + d_back[0] - BALL_EXPOSE + ball_r
    bxb = XC + d_press[1] + BALL_EXPOSE - ball_r
    return sphere(ball_r, (bxa, H, 0)).union(sphere(ball_r, (bxb, H, 0)))


def _header(u, v_top, n, rows=1):
    """2.54 排針（局部：板面 z=0，針往 +z）；u：第一排針的 u，v_top：第一根針的 v，往 -v 排"""
    us = [u + 2.54 * r for r in range(rows)]
    base = box(min(us) - 1.27, max(us) + 1.27, v_top - 2.54 * (n - 0.5), v_top + 1.27, 0, 2.5)
    pins = _merge([box(uu - 0.32, uu + 0.32, v_top - 2.54 * k - 0.32, v_top - 2.54 * k + 0.32, -3.0, 8.5)
                   for uu in us for k in range(n)])
    return base, pins


def adc_board():
    """ADS1256 藍板（簡化外形，孔位與排針位置由照片推估）
    局部座標照照片看：u 往右、v 往上、z 往元件面外；裝上去後元件面朝 -Z，文字正向。回傳 {顏色鍵: 零件}"""
    hu, hv = ADC_W / 2, ADC_H / 2
    pcb = box(-hu, hu, -hv, hv, -ADC_T, 0).edges("|Z").fillet(3)
    for sx in (-1, 1):
        for sy in (-1, 1):
            pcb = pcb.cut(cyl(1.6, (sx * ADC_HOLE_DX / 2, sy * ADC_HOLE_DY / 2, -ADC_T - 1), "z", ADC_T + 2))
    ics = [box(-6.5, -1.3, -6.6, 3.6, 0, 1.8),        # U1 ADS1256（SSOP-28）
           box(-14.0, -9.0, 10.6, 14.6, 0, 1.6),      # U2 基準電壓
           box(-1.3, 5.2, -19.0, -15.4, 0, 1.6),      # U5 LDO（SOT-223）
           box(10.5, 17.5, 13.2, 20.2, 0, 4.0)]       # L1
    j2_base, j2_pins = _header(-28.3, 5.5, 8, rows=2)  # J2 AIN0..7
    j1_base, j1_pins = _header(22.4, 0.2, 8)           # J1 DVDD SCLK DIN DOUT DRDY CS RESET DGND
    xh = box(26.0, 31.5, 6.5, 14.0, 0, 7.0)            # J3 +5V／GND（XH2.54）
    crystal = box(1.3, 12.3, -12.0, -7.5, 0, 3.5).edges("|Z").fillet(2.2)
    t = lambda w: w.rotate((0, 0, 0), (0, 1, 0), 180).translate((ADC_C[0], ADC_C[1], -EXT / 2 - ADC_PLATE_T - ADC_STANDOFF - ADC_T))
    return {"pcb": t(pcb), "black": t(_merge(ics + [j2_base, j1_base])), "pin": t(_merge([j2_pins, j1_pins])),
            "white": t(xh), "chrome": t(crystal)}


def pico_board():
    """Raspberry Pi Pico（簡化）：局部 u 沿長邊、USB 在 -u；z=0 是排針那面（GPIO 絲印），元件面在 z=-1
    翻面裝：排針面朝 -Z（朝外），元件面朝轉接板。回傳 {顏色鍵: 零件}"""
    hu, hv = PICO_L / 2, PICO_W / 2
    pcb = box(-hu, hu, -hv, hv, -PICO_T, 0)
    for sx in (-1, 1):
        for sy in (-1, 1):
            pcb = pcb.cut(cyl(1.05, (sx * PICO_HOLE_DX / 2, sy * PICO_HOLE_DY / 2, -PICO_T - 1), "z", PICO_T + 2))
    us = [-19 * 1.27 + 2.54 * k for k in range(20)]
    bases = [box(us[0] - 1.27, us[-1] + 1.27, v - 1.27, v + 1.27, 0, 2.5) for v in (-PICO_ROW / 2, PICO_ROW / 2)]
    pins = [box(u - 0.32, u + 0.32, v - 0.32, v + 0.32, -PICO_T - 1.5, 8.5) for u in us for v in (-PICO_ROW / 2, PICO_ROW / 2)]
    ics = [box(-3.5, 3.5, -3.5, 3.5, -PICO_T - 1.0, -PICO_T),                            # RP2040
           box(-hu - 1.3, -hu + 4.5, -3.75, 3.75, -PICO_T - 2.6, -PICO_T),                # micro USB（寬 7.5）
           box(-hu + 9.0, -hu + 13.0, 2.0, 6.0, -PICO_T - 1.5, -PICO_T)]                  # BOOTSEL
    t = lambda w: w.rotate((0, 0, 0), (1, 0, 0), 180).translate(
        (PICO_C[0], PICO_C[1], -EXT / 2 - ADC_PLATE_T - PICO_STANDOFF - PICO_T))
    return {"pico": t(pcb), "black": t(_merge(ics + bases)), "pin": t(_merge(pins))}


def standoff_ff(af, L, d=3):
    """六角母母銅柱（局部：底面 z=0，往 +z）"""
    return _hex(af, L, 0).cut(cq.Workplane("XY").circle(d * 0.42).extrude(L))


def rail():
    """MGN9 滑軌（倒掛：安裝面朝上鎖在橫樑底面）"""
    y0, y1 = RAIL_Y0 - RAIL_H, RAIL_Y0
    r = box(-RAIL_L / 2, RAIL_L / 2, y0, y1, -RAIL_W / 2, RAIL_W / 2)
    r = r.edges("|X").chamfer(0.4)
    for zs in (-1, 1):   # 鋼珠溝（兩列）
        r = r.cut(cyl(0.8, (-RAIL_L / 2 - 1, y0 + 1.6, zs * RAIL_W / 2), "x", RAIL_L + 2))
    for x in rail_hole_xs():
        r = r.cut(cyl(RAIL_D / 2, (x, y0 - 1, 0), "y", RAIL_H + 2)).cut(cyl(RAIL_CB_D / 2, (x, y0 - 1, 0), "y", RAIL_CB_H + 1))
    return r


def rail_hole_xs():
    n = int((RAIL_L - 2 * RAIL_E) / RAIL_P) + 1
    return [-RAIL_L / 2 + RAIL_E + i * RAIL_P for i in range(n)]


def block():
    """MGN9C 滑塊：鋼製本體 + 兩端端蓋與防塵片 + 注油孔 + 4×M3"""
    y0, y1 = BLK_FACE_Y, RAIL_Y0 - BLK_GAP
    chan = box(-40, 40, RAIL_Y0 - RAIL_H - 0.2, RAIL_Y0 + 1, -RAIL_W / 2 - 0.25, RAIL_W / 2 + 0.25)
    body = box(ARM_XC - BLK_L1 / 2, ARM_XC + BLK_L1 / 2, y0, y1, -BLK_W / 2, BLK_W / 2).edges("|X").chamfer(0.5).cut(chan.translate((ARM_XC, 0, 0)))
    for x, z in blk_holes():
        body = body.cut(cyl(1.25, (x, y0 - 1, z), "y", BLK_THREAD_DEPTH + 1))
    caps, seals = [], []
    for s in (-1, 1):
        xa = ARM_XC + s * BLK_L1 / 2
        cap = box(min(xa, xa + s * 3.5), max(xa, xa + s * 3.5), y0 + 0.3, y1, -BLK_W / 2 + 0.3, BLK_W / 2 - 0.3).cut(chan.translate((ARM_XC, 0, 0)))
        cap = cap.cut(cyl(0.9, (min(xa, xa + s * 3.5) - 0.1, y0 + 2.2, 0), "x", 3.7))   # 注油孔
        xb = xa + s * 3.5
        seal = box(min(xb, xb + s * 1.5), max(xb, xb + s * 1.5), y0 + 0.3, y1, -BLK_W / 2 + 0.3, BLK_W / 2 - 0.3).cut(chan.translate((ARM_XC, 0, 0)))
        caps.append(cap)
        seals.append(seal)
    return body, _merge(caps), _merge(seals)


# ---------------- 其他標準件的位置 ----------------
def place_hardware():
    # 滑軌鎖橫樑：M3×8 + M3 T 型螺帽（螺絲由滑軌下方往上）
    for x in rail_hole_xs():
        bearing = (x, RAIL_Y0 - RAIL_H + RAIL_CB_H, 0)
        add_hw("M3x8_SHCS", place(shcs(3, 8), bearing, (0, 1, 0), (1, 0, 0)))
        tnut_at((x, RAIL_Y0, 0), (0, 1, 0), (1, 0, 0), d=3)
    # 托架鎖滑塊：M3×25，由固定臂下方往上
    for x, z in blk_holes():
        add_hw(f"M3x{BLK_SCREW_L:g}_SHCS", place(shcs(3, BLK_SCREW_L), (x, ARM_Y[0] + BLK_CB_DEPTH, z), (0, 1, 0), (1, 0, 0)))
    # 荷重計固定端：M5×35，由背板外側
    bx0 = XC + d_back[0]
    for y in lc_fix_holes_y():
        add_hw(f"M5x{LC_FIX_SCREW_L:g}_SHCS", place(shcs(5, LC_FIX_SCREW_L), (bx0 + LC_FIX_CB, y, 0), (1, 0, 0), (0, 0, 1)))
    # 壓板：M4×10 低頭（DIN 7984）
    x1 = XC + d_press[1]
    for y in lc_load_holes_y():
        add_hw(f"M4x{PRESS_SCREW_L:g}_DIN7984", place(shcs(4, PRESS_SCREW_L, 7.0, 2.8, 2.5), (x1 - PRESS_CB, y, 0), (-1, 0, 0), (0, 0, 1)))
    # 限位：M4×30 止付螺絲 + 背板內側鎖定螺帽
    tip = XC - LC_W / 2 - 1.0
    add_hw("M4x30_set_screw", place(set_screw(4, 30), (tip - 30, limit_y(), 0), (1, 0, 0), (0, 0, 1)))
    add_hw("M4_hex_nut", place(hex_nut(4, 7.0, 3.2), (XC + d_back[1], limit_y(), 0), (1, 0, 0), (0, 0, 1)))
    # 夾爪鎖托架：M3×8，由托架底面往上
    for x in M3_HOLES_X:
        add_hw(f"M3x{CRADLE_SCREW_L:g}_SHCS", place(shcs(3, CRADLE_SCREW_L), (x, Y_PLATE + CRADLE_CB, M3_HOLES_Z), (0, 1, 0), (1, 0, 0)))
    # 托架鎖底板：M5×25 手轉螺絲；定位銷 Ø5×12
    y_top = H - MOTOR_R * math.cos(math.radians(60))
    for x, z in interface_points()["screw"]:
        add_hw("M5x25_thumb_screw", place(thumb_screw(5, 25), (x, y_top, z), (0, -1, 0), (1, 0, 0)))
    for x, z in interface_points()["dowel"]:
        add_hw("dowel_pin_D5x12", place(dowel(5, 12), (x, Y_PLATE - 5, z), (0, 1, 0), (1, 0, 0)))   # 壓入 5，露出 7
    # 底板鎖縱向鋁擠：M5×10 圓柱頭（沉頭）+ T 型螺帽
    for x, z in base_plate_holes():
        frame_fastener((x, Y_PLATE - PLATE_CB_H, z), (0, -1, 0), (0, 0, 1), L=10, kind="sh")
        tnut_at((x, EXT, z), (0, -1, 0), (0, 0, 1))
    # ADS1256 轉接板：M5×10 圓頭 + T 型螺帽；銅柱兩端各一顆 M3×6（轉接板背面沉頭、板子正面）
    zf = -EXT / 2 - ADC_PLATE_T
    for x, y, axis in adc_mount_pts():
        frame_fastener((x, y, zf), (0, 0, 1), axis, L=10)
        tnut_at((x, y, -EXT / 2), (0, 0, 1), axis)
    for x, y in adc_holes():
        add_hw(f"M3x{ADC_STANDOFF:g}_standoff_FF", place(standoff_ff(5.5, ADC_STANDOFF), (x, y, zf), (0, 0, -1), (1, 0, 0)))
        add_hw("M3x6_SHCS", place(shcs(3, 6), (x, y, -EXT / 2 - 3.2), (0, 0, -1), (1, 0, 0)))
        add_hw("M3x6_SHCS", place(shcs(3, 6), (x, y, zf - ADC_STANDOFF - ADC_T), (0, 0, 1), (1, 0, 0)))
    # Pico 固定板：M5×10 圓頭 + T 型螺帽；M2×8 銅柱，背面 M2×6、Pico 那面 M2×5
    for x, y, axis in pico_mount_pts():
        frame_fastener((x, y, zf), (0, 0, 1), axis, L=10)
        tnut_at((x, y, -EXT / 2), (0, 0, 1), axis)
    m2 = lambda L: shcs(2, L, 3.8, 2.0, 1.5)
    for x, y in pico_holes():
        add_hw(f"M2x{PICO_STANDOFF:g}_standoff_FF", place(standoff_ff(3.5, PICO_STANDOFF, d=2), (x, y, zf), (0, 0, -1), (1, 0, 0)))
        add_hw("M2x6_SHCS", place(m2(6), (x, y, -EXT / 2 - 2.2), (0, 0, -1), (1, 0, 0)))
        add_hw("M2x5_SHCS", place(m2(5), (x, y, zf - PICO_STANDOFF - PICO_T), (0, 0, 1), (1, 0, 0)))


def gripper_ref(path):
    """夾爪參考：STEP 中本體繞 Z 轉了 30°，轉正後放到馬達軸 (0, H)、背面在 Z = GRIP_Z0"""
    s = cq.importers.importStep(path)
    return s.rotate((0, 0, 0), (0, 0, 1), -30).translate((0, H, GRIP_Z0))


COLORS = {"alu": (0.78, 0.80, 0.82), "alu_dark": (0.62, 0.64, 0.67), "steel": (0.24, 0.35, 0.59), "black": (0.12, 0.12, 0.13),
          "zinc": (0.70, 0.71, 0.66), "contact": (0.85, 0.60, 0.0), "lc": (0.70, 0.72, 0.74), "rail": (0.55, 0.57, 0.60),
          "cap": (0.75, 0.15, 0.12), "cradle": (0.48, 0.55, 0.37), "white": (0.95, 0.95, 0.93), "chrome": (0.82, 0.83, 0.85),
          "ref": (0.60, 0.56, 0.80), "print": (0.93, 0.55, 0.15), "pcb": (0.08, 0.30, 0.68), "pin": (0.88, 0.72, 0.25),
          "brass": (0.80, 0.66, 0.32), "pico": (0.10, 0.45, 0.20)}


def build_parts():
    """回傳 [(名稱, Workplane, 顏色鍵)]"""
    HW.clear()
    items = [("base_plate", base_plate(), "steel"), ("cradle_D4310_gripper", cradle(), "cradle"),
             ("loadcell_bracket", lc_bracket(), "steel"), ("press_plate", press_plate(), "contact")]
    body, caps, seals = block()
    items += [("loadcell_2kg_80x12.7", load_cell(), "lc"),
              ("shim_1.5", shim(), "chrome"), ("steel_ball_D8_x2", balls(), "chrome"),
              ("MGN9_rail_200", rail(), "rail"), ("MGN9C_block_body", body, "rail"), ("MGN9C_end_caps", caps, "cap"),
              ("MGN9C_end_seals", seals, "black"), ("ads1256_adapter_plate", adc_plate(), "print")]
    items += [(f"ADS1256_board_{k}", v, k) for k, v in adc_board().items()]
    items += [(f"long_extension_{n}", long_extension(sx * LONG_X), "print") for sx, n in ((-1, "L"), (1, "R"))]
    items += [("pico_holder", pico_plate(), "print")] + [(f"RPi_Pico_{k}", v, k) for k, v in pico_board().items()]
    for k, v in frame().items():
        items.append((k, v, "alu" if k.startswith("2020") else "alu_dark"))
    place_hardware()
    for k, lst in HW.items():
        items.append((f"{k}_x{len(lst)}", _merge(lst), "zinc" if k.startswith("Tnut") else
                      ("chrome" if k.startswith("dowel") else "brass" if "standoff" in k else "black")))
    return items


def main():
    items = build_parts()
    asm = cq.Assembly(name="loadcell_fixture_v2")
    for k, shape, col in items:
        asm.add(shape, name=k, color=cq.Color(*COLORS[col]))
    for k, shape, _ in items[:4]:
        cq.exporters.export(shape, os.path.join(OUT, f"{k}.step"))
    cq.exporters.export(cradle("print"), os.path.join(OUT, "cradle_D4310_gripper_PRINT.step"))
    cq.exporters.export(shim(), os.path.join(OUT, "shim_1.5.step"))
    cq.exporters.export(adc_plate(), os.path.join(OUT, "ads1256_adapter_plate_PRINT.step"))
    cq.exporters.export(pico_plate(), os.path.join(OUT, "pico_holder_PRINT.step"))
    # 單件：原點移到斷面中心、一端在 z=0
    cq.exporters.export(long_extension(0).translate((0, -EXT / 2, -(EXT / 2 + LONG_L))), os.path.join(OUT, "long_extension_PRINT_x2.step"))
    cq.exporters.export(long_extension(0, LONG_EXT_TEST_L).translate((0, -EXT / 2, -(EXT / 2 + LONG_L))),
                        os.path.join(OUT, "long_extension_TEST_30mm.step"))
    asm.export(os.path.join(OUT, "loadcell_fixture_v2_asm.step"))
    if len(sys.argv) > 1:
        asm.add(gripper_ref(sys.argv[1]), name="REF_anvil_gripper_D4310", color=cq.Color(*COLORS["ref"]))
        asm.export(os.path.join(OUT, "loadcell_fixture_v2_with_gripper.step"))

    print(f"XC(荷重計中心 X) = {XC:.3f}")
    print(f"鋼珠接觸點 X = {XC + back_contact:.2f} / {XC + press_contact:.2f}，間距 {press_contact - back_contact:.2f}")
    print(f"荷重計 Y {LC_Y0:.1f}..{LC_Y1:.1f}，滑塊面 Y {BLK_FACE_Y:.1f}，橫樑 Y {BEAM_Y[0]:.1f}..{BEAM_Y[1]:.1f}")
    print(f"鋁擠裁切：前橫桿 {CROSS_L:.1f} ×1、縱向 {LONG_L:.1f} ×2、立柱 {POST_L:.1f} ×2、橫樑 {BEAM_L:.1f} ×1；滑軌 {RAIL_L:.0f}")
    print(f"滑塊螺絲沉頭深 {BLK_CB_DEPTH:.2f}")
    print("標準件：" + "、".join(f"{k} ×{len(v)}" for k, v in HW.items()))
    return asm


if __name__ == "__main__":
    main()
