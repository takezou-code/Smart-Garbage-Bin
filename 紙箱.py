import math
import time
from build123d import *
from ocp_vscode import show, Camera

# =====================================================================
# 0. 開關蓋模擬設定
# =====================================================================
SERVO_ANGLE = 60.0         # 單幀檢視角度（7.2°=全關，109.9°=90°全開）
SHOW_GHOST_LIMITS = True   # 疊加顯示「全關」與「90°全開」半透明殘影
RUN_ANIMATION = False      # 改成 True 按 Ctrl+F5 可連續播放開關蓋動畫

# =====================================================================
# 1. 紙箱尺寸（32 x 28 x 26 cm）與薄壁化 M3 夾板參數（單位：mm）
# =====================================================================
bin_l = 320.0          # X 軸：長度 32 公分
bin_w = 280.0          # Y 軸：寬度 28 公分（Y=0 為後側轉軸）
bin_h = 260.0          # Z 軸：高度 26 公分
cardboard_t = 4.0      # 瓦楞紙板厚度

# M3 x 12mm 螺絲夾緊規格（兩片薄塑膠片對夾紙板）
m3_clear_d = 3.3       # 外側塑膠片 M3 過孔直徑（螺絲自由穿過）
m3_tap_d = 2.75        # 內側塑膠片 M3 自攻底孔直徑（可直接攻牙鎖緊，亦可加裝 M3 螺帽）

# 零件 1 & 1B：薄壁雙片夾板式 SG90 支架參數
wall_outer_t = 1.6     # 桶壁外側夾板厚度（薄型化）
wall_inner_t = 1.8     # 桶壁內側背壓板厚度（1.6 + 4.0 + 1.8 = 7.4mm，完美適配 M3x12mm）
clip_top_t = 1.8       # 頂部跨橋厚度（含加強肋）
locator_lip_h = 7.0    # 內側定位短唇高度（僅作掛靠定位，真正夾緊靠下方兩顆 M3 螺絲）
outer_skirt_h = 24.0   # 外側夾板向下延伸高度
clip_width = 48.0      # 總寬度（左右兩側留出 M3 鎖孔耳朵，避開 SG90 機身）
clamp_y_center = 41.0  # 夾座中心距離後牆的最佳位置
wall_screw_offset = 19.5  # 兩顆 M3 螺絲相對中心的 Y 偏移（孔距 39mm，完全避開 SG90）
wall_screw_z = 247.0   # 桶壁 M3 夾緊螺絲高度

# SG90 標準尺寸（含 0.4mm 列印公差）
sg90_body_l = 23.4
sg90_body_w = 12.6
sg90_hole_dist = 27.2
sg90_screw_d = 1.8     # SG90 原廠 M2 自攻螺絲底孔
cavity_depth = 16.5    # 鎖孔板後方留給馬達本體的淨空
plate_thick = 2.2      # 薄型化 SG90 鎖孔板（搭配加強肋維持高剛性）

# 空間座標推導
z_hinge = bin_h + clip_top_t                         # 261.8 mm（上蓋底面與轉軸高度）
z_shaft = 243.0                                      # 馬達轉軸高度
y_shaft = clamp_y_center - 5.5                       # 35.5 mm
x_wall_in = bin_l / 2 - cardboard_t                  # 156.0 mm（右側紙板內表面）
x_plate_back = x_wall_in - wall_inner_t - cavity_depth  # 137.7 mm
x_plate_face = x_plate_back - plate_thick            # 135.5 mm
x_arm_center = 125.0                                 # 推桿中心 X 座標

# 零件 2：薄壁加強筋流線推桿 + 香菇頭圓銷參數
arm_length = 75.0
arm_root_r = 5.5
arm_tip_r = 3.0
arm_base_t = 2.2       # 桿身基礎厚度（大幅薄型化）
arm_rib_h = 1.0        # 周邊加強凸緣高度（總厚 3.2mm，輕量又抗彎）
pin_neck_r = 1.85      # 圓銷頸部半徑（Ø3.7mm）
pin_head_r = 2.75      # 香菇頭防脫凸緣半徑（Ø5.5mm）

# 零件 3 & 3B：薄壁三角形加強肋 L 型鑰匙孔滑槽 + 上蓋夾緊壓條
slot_offset_d = 10.0   # 滑槽中心距蓋底距離
slot_width = 4.2       # 窄滑槽寬度（配 Ø3.7mm 頸部，留 0.5mm 順暢間隙）
slot_s_start = 47.0
slot_s_end = 114.0
keyhole_s = 122.0      # 尾端鑰匙孔裝配入口
keyhole_r = 3.05       # 鑰匙孔半徑（Ø6.1mm）
bracket_wall_t = 2.0   # 垂直滑槽牆薄型化至 2.0mm
flange_t = 1.8         # L 型頂部翼板厚度 1.8mm
flange_w = 11.5        # L 型頂部翼板寬度
lid_strip_t = 1.5      # 上蓋頂面夾緊壓條厚度（1.5 + 4.0 + 1.8 = 7.3mm，適配 M3x12mm）
lid_screw_s1 = 44.5    # 上蓋前端 M3 夾緊孔位置
lid_screw_s2 = 126.5   # 上蓋後端 M3 夾緊孔位置
lid_screw_z_local = 6.8  # M3 孔在翼板上的偏心位置（避開垂直牆與滑動銷）
x_bracket_face = x_arm_center - (arm_base_t + arm_rib_h) / 2 - 0.6  # 122.7 mm

# =====================================================================
# 2. 精確運動學與 M3 × 12mm 鎖固厚度驗證
# =====================================================================
def solve_kinematics(servo_deg: float):
    rad = math.radians(servo_deg)
    y_p = y_shaft + arm_length * math.cos(rad)
    z_p = z_shaft + arm_length * math.sin(rad)
    dy, dz = y_p, z_p - z_hinge
    dist = math.hypot(dy, dz)
    if dist <= slot_offset_d:
        return 0.0, 0.0, y_p, z_p
    lid_deg = math.degrees(math.atan2(dz, dy) + math.asin(slot_offset_d / dist))
    s_pos = math.sqrt(dist * dist - slot_offset_d * slot_offset_d)
    return lid_deg, s_pos, y_p, z_p

theta_closed = math.degrees(math.asin((z_hinge - slot_offset_d - z_shaft) / arm_length))
theta_open_90 = math.degrees(math.acos((slot_offset_d - y_shaft) / arm_length))

print("=" * 66)
print("【M3 × 12mm 雙片夾板薄型化設計 — 幾何與鎖固檢查】")
print(f"  1. 桶壁夾緊總厚：{wall_outer_t} + {cardboard_t} + {wall_inner_t} = {wall_outer_t+cardboard_t+wall_inner_t:.1f} mm（M3x12 螺絲餘裕 {12-(wall_outer_t+cardboard_t+wall_inner_t):.1f} mm）")
print(f"  2. 上蓋夾緊總厚：{lid_strip_t} + {cardboard_t} + {flange_t} = {lid_strip_t+cardboard_t+flange_t:.1f} mm（M3x12 螺絲餘裕 {12-(lid_strip_t+cardboard_t+flange_t):.1f} mm）")
print(f"  3. 開合行程驗證：馬達 {theta_closed:.1f}° (全關 0°) -> {theta_open_90:.1f}° (全開 90°)")
print("=" * 66)

# =====================================================================
# 3. 參考用：32x28x26cm 瓦楞紙箱本體與上蓋（不匯出 STL）
# =====================================================================
with BuildPart() as bin_body:
    with Locations((0, bin_w / 2, 0)):
        Box(bin_l, bin_w, bin_h, align=(Align.CENTER, Align.CENTER, Align.MIN))
    with Locations((0, bin_w / 2, cardboard_t)):
        Box(bin_l - cardboard_t * 2, bin_w - cardboard_t * 2, bin_h,
            align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

with BuildPart() as bin_lid_raw:
    with Locations((0, bin_w / 2, z_hinge)):
        Box(bin_l, bin_w, cardboard_t, align=(Align.CENTER, Align.CENTER, Align.MIN))

# =====================================================================
# 4. 零件 1：薄壁圓角 SG90 夾座 + 零件 1B：桶壁 M3 夾緊背板
# =====================================================================
mount_z_bottom = 234.0
mount_h = z_hinge - mount_z_bottom

with BuildPart() as servo_clamp_mount:
    # A. 外側薄壁圓角夾板（厚 1.6mm，四角圓角 R=3.5mm）
    with BuildSketch(Plane.YZ.offset(bin_l / 2)):
        with Locations((clamp_y_center, bin_h + clip_top_t - (outer_skirt_h + clip_top_t) / 2)):
            RectangleRounded(clip_width, outer_skirt_h + clip_top_t, radius=3.5)
    extrude(amount=wall_outer_t)

    # B. 頂部薄壁水平跨橋（厚 1.8mm，連接外側夾板與內側馬達座）
    bridge_start_x = x_plate_back - plate_thick
    bridge_len = (bin_l / 2 + wall_outer_t) - bridge_start_x
    with Locations((bridge_start_x, clamp_y_center, bin_h)):
        Box(bridge_len, clip_width, clip_top_t, align=(Align.MIN, Align.CENTER, Align.MIN))
    # 頂部跨橋前後邊緣圓角
    try:
        top_edges = servo_clamp_mount.edges().filter_by(Axis.X).sort_by(Axis.Z)[-2:]
        fillet(top_edges, radius=1.2)
    except Exception:
        pass

    # C. 內側定位短唇（厚 1.6mm、高 7mm，掛上紙箱時自動對齊高度）
    with Locations((x_wall_in - wall_inner_t, clamp_y_center, bin_h - locator_lip_h)):
        Box(wall_inner_t, clip_width, locator_lip_h + 0.5, align=(Align.MIN, Align.CENTER, Align.MIN))

    # D. 前方薄壁 SG90 鎖孔板（厚 2.2mm，底部圓角）
    with BuildSketch(Plane.YZ.offset(x_plate_face)):
        with Locations((clamp_y_center, mount_z_bottom + mount_h / 2)):
            RectangleRounded(clip_width, mount_h, radius=3.0)
    extrude(amount=plate_thick)

    # 挖出 SG90 機身開放式插槽與 M2 鎖孔
    slot_top_z = z_shaft + sg90_body_w / 2
    with Locations((x_plate_face + plate_thick / 2, clamp_y_center, mount_z_bottom - 1)):
        Box(plate_thick + 2, sg90_body_l, slot_top_z - (mount_z_bottom - 1),
            align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
    with Locations(
        (x_plate_face + plate_thick / 2, clamp_y_center - sg90_hole_dist / 2, z_shaft),
        (x_plate_face + plate_thick / 2, clamp_y_center + sg90_hole_dist / 2, z_shaft),
    ):
        Cylinder(radius=sg90_screw_d / 2, height=plate_thick + 2, rotation=(0, 90, 0), mode=Mode.SUBTRACT)

    # E. L 型轉角三角形加強肋（支撐薄型 2.2mm 馬達鎖孔板，抵抗推桿反作用力）
    rib_t = 1.8
    for sign in (-1, 1):
        rib_y = clamp_y_center + sign * (clip_width / 2 - rib_t / 2 - 1.0)
        with BuildSketch(Plane.XZ.offset(rib_y)):
            Polygon(
                [
                    (x_plate_back, bin_h),
                    (x_plate_back + 11.0, bin_h),
                    (x_plate_back, bin_h - 11.0),
                ],
                align=None,
            )
        extrude(amount=rib_t / 2, both=True)

    # F. 鑽出兩顆 M3 夾緊螺絲過孔（Ø3.3mm，穿過外側夾板）
    for sign in (-1, 1):
        with Locations((bin_l / 2 + wall_outer_t / 2, clamp_y_center + sign * wall_screw_offset, wall_screw_z)):
            Cylinder(radius=m3_clear_d / 2, height=wall_outer_t + 3, rotation=(0, 90, 0), mode=Mode.SUBTRACT)

# 零件 1B：桶壁內側 M3 夾緊背板（厚 1.8mm，四角圓角 R=3.5mm）
with BuildPart() as wall_clamp_plate:
    with BuildSketch(Plane.YZ.offset(x_wall_in - wall_inner_t)):
        with Locations((clamp_y_center, wall_screw_z)):
            RectangleRounded(clip_width, 13.0, radius=3.5)
    extrude(amount=wall_inner_t)
    for sign in (-1, 1):
        with Locations((x_wall_in - wall_inner_t / 2, clamp_y_center + sign * wall_screw_offset, wall_screw_z)):
            Cylinder(radius=m3_tap_d / 2, height=wall_inner_t + 2, rotation=(0, 90, 0), mode=Mode.SUBTRACT)

# =====================================================================
# 5. 參考用 SG90 伺服馬達與 M3 × 12mm 螺絲示意（不匯出 STL）
# =====================================================================
with BuildPart() as dummy_sg90:
    with Locations((x_plate_face - 1.25, clamp_y_center, z_shaft)):
        Box(2.5, 32.4, 11.8)
    with Locations((x_plate_face + 16.0 - 22.7 / 2, clamp_y_center, z_shaft)):
        Box(22.7, 22.5, 11.8)
    with Locations((x_plate_face - 6.7 - 2.5, y_shaft, z_shaft)):
        Cylinder(radius=2.4, height=5.0, rotation=(0, 90, 0))

with BuildPart() as dummy_wall_screws:
    for sign in (-1, 1):
        sy = clamp_y_center + sign * wall_screw_offset
        # 螺絲頭（外側）
        with Locations((bin_l / 2 + wall_outer_t + 1.0, sy, wall_screw_z)):
            Cylinder(radius=2.7, height=2.0, rotation=(0, 90, 0))
        # M3x12 螺桿（穿透外夾板 + 紙板 + 內背板）
        with Locations((bin_l / 2 + wall_outer_t - 6.0, sy, wall_screw_z)):
            Cylinder(radius=1.5, height=12.0, rotation=(0, 90, 0))

# =====================================================================
# 6. 零件 2：薄壁加強筋流線錐形推桿 + 香菇頭圓銷（免支撐列印）
# =====================================================================
with BuildPart() as push_arm_local:
    # A. 薄型基礎桿身（厚 2.2mm）
    with BuildSketch():
        Circle(radius=arm_root_r)
        with Locations((arm_length, 0)):
            Circle(radius=arm_tip_r)
        Polygon([(0, arm_root_r), (arm_length, arm_tip_r), (arm_length, -arm_tip_r), (0, -arm_root_r)], align=None)
    extrude(amount=arm_base_t)

    # B. 周邊 I 型加強凸緣（高 1.0mm，外輪廓同桿身、中央挖空，兼顧極薄與抗彎）
    with BuildSketch(Plane.XY.offset(arm_base_t)):
        Circle(radius=arm_root_r)
        with Locations((arm_length, 0)):
            Circle(radius=arm_tip_r)
        Polygon([(0, arm_root_r), (arm_length, arm_tip_r), (arm_length, -arm_tip_r), (0, -arm_root_r)], align=None)
        with Locations((18.0, 0)):
            SlotOverall(width=46.0, height=2.6, mode=Mode.SUBTRACT)
    extrude(amount=arm_rib_h)

    # C. 中央減重通孔
    with BuildSketch(Plane.XY.offset(-1)):
        Polygon([(24.0, 2.0), (55.0, 0.9), (55.0, -0.9), (24.0, -2.0)], align=None)
    extrude(amount=arm_base_t + arm_rib_h + 2, mode=Mode.SUBTRACT)

    # D. 前端一體成型香菇頭圓銷（45° 免支撐錐面）
    pin_base_z = arm_base_t + arm_rib_h
    neck_h = bracket_wall_t + 0.5
    with Locations((arm_length, 0, pin_base_z)):
        Cylinder(radius=pin_neck_r, height=neck_h, align=(Align.CENTER, Align.CENTER, Align.MIN))
    with Locations((arm_length, 0, pin_base_z + neck_h)):
        Cone(bottom_radius=pin_neck_r, top_radius=pin_head_r, height=1.3, align=(Align.CENTER, Align.CENTER, Align.MIN))
    with Locations((arm_length, 0, pin_base_z + neck_h + 1.3)):
        Cylinder(radius=pin_head_r, height=0.8, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # E. 尾端內嵌 SG90 原廠一字擺臂凹槽
    with Locations((7.0, 0, 0)):
        Box(18.0, 5.8, 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
    with Locations((0, 0, -1)):
        Cylinder(radius=2.3, height=pin_base_z + 2, align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
    with Locations((11.0, 0, -1)):
        Cylinder(radius=0.9, height=pin_base_z + 2, align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

# =====================================================================
# 7. 零件 3：薄壁加強 L 型鑰匙孔滑槽 + 零件 3B：上蓋夾緊壓條
# =====================================================================
bracket_x_start = 39.0
bracket_x_end = 132.0
bracket_len = bracket_x_end - bracket_x_start  # 93.0 mm
bracket_x_mid = (bracket_x_start + bracket_x_end) / 2
bracket_drop = slot_offset_d + keyhole_r + 2.3  # 15.35 mm

with BuildPart() as lid_slot_bracket_local:
    # A. 薄壁垂直滑槽主牆（厚 2.0mm，下方圓角）
    with BuildSketch():
        with Locations((bracket_x_mid, bracket_drop / 2)):
            RectangleRounded(bracket_len, bracket_drop, radius=2.5)
        # 頂部保持平直對齊上蓋底面
        with Locations((bracket_x_mid, 1.5)):
            Rectangle(bracket_len, 3.0)
    extrude(amount=bracket_wall_t)

    # B. 薄壁頂部 L 型水平翼板（厚 1.8mm、寬 11.5mm，外角圓角 R=2.5mm）
    with BuildSketch(Plane.XZ):
        with Locations((bracket_x_mid, flange_w / 2)):
            RectangleRounded(bracket_len, flange_w, radius=2.5)
        with Locations((bracket_x_mid, 1.5)):
            Rectangle(bracket_len, 3.0)
    extrude(amount=flange_t)

    # C. L 型轉角 3 處三角形加強肋（加強薄翼板抗拉強度，且完全避開滑動銷）
    for gx in (56.0, 85.5, 113.0):
        with BuildSketch(Plane.YZ.offset(gx)):
            Polygon(
                [
                    (flange_t, bracket_wall_t),
                    (flange_t + 4.8, bracket_wall_t),
                    (flange_t, bracket_wall_t + 6.5),
                ],
                align=None,
            )
        extrude(amount=0.8, both=True)

    # D. 挖出「窄工作滑槽（4.2mm）+ 尾端鑰匙孔裝配入口（6.1mm）」
    with BuildSketch():
        with Locations(((slot_s_start + slot_s_end) / 2, slot_offset_d)):
            SlotOverall(width=(slot_s_end - slot_s_start) + slot_width, height=slot_width)
        with Locations(((slot_s_end + keyhole_s) / 2, slot_offset_d)):
            SlotOverall(width=(keyhole_s - slot_s_end) + slot_width, height=slot_width)
        with Locations((keyhole_s, slot_offset_d)):
            Circle(radius=keyhole_r)
    extrude(amount=bracket_wall_t + 2, both=True, mode=Mode.SUBTRACT)

    # E. 水平翼板前後兩端鑽出 M3 夾緊底孔（Ø2.75mm）
    for sx in (lid_screw_s1, lid_screw_s2):
        with Locations((sx, flange_t / 2, lid_screw_z_local)):
            Cylinder(radius=m3_tap_d / 2, height=flange_t + 3, rotation=(90, 0, 0), mode=Mode.SUBTRACT)

# 零件 3B：上蓋頂面 M3 夾緊壓條（厚 1.5mm，四角圓角 R=2.5mm）
with BuildPart() as lid_clamp_strip_local:
    with BuildSketch(Plane.XZ.offset(cardboard_t)):
        with Locations((bracket_x_mid, flange_w / 2)):
            RectangleRounded(bracket_len, flange_w, radius=2.5)
    extrude(amount=lid_strip_t)
    for sx in (lid_screw_s1, lid_screw_s2):
        with Locations((sx, -cardboard_t - lid_strip_t / 2, lid_screw_z_local)):
            Cylinder(radius=m3_clear_d / 2, height=lid_strip_t + 3, rotation=(90, 0, 0), mode=Mode.SUBTRACT)

# 上蓋 M3 x 12mm 螺絲示意（不匯出 STL）
with BuildPart() as dummy_lid_screws_local:
    for sx in (lid_screw_s1, lid_screw_s2):
        with Locations((sx, -cardboard_t - lid_strip_t - 1.0, lid_screw_z_local)):
            Cylinder(radius=2.7, height=2.0, rotation=(90, 0, 0))
        with Locations((sx, -cardboard_t - lid_strip_t + 6.0, lid_screw_z_local)):
            Cylinder(radius=1.5, height=12.0, rotation=(90, 0, 0))

# =====================================================================
# 8. 動態組裝定位函式
# =====================================================================
hinge_axis = Axis((0, 0, z_hinge), (1, 0, 0))
shaft_axis = Axis((0, y_shaft, z_shaft), (1, 0, 0))

def build_pose(servo_deg: float):
    lid_deg, _, _, _ = solve_kinematics(servo_deg)
    arm_p = (
        push_arm_local.part
        .rotate(Axis.Y, -90)
        .rotate(Axis.X, -90)
        .translate((x_arm_center + (arm_base_t + arm_rib_h) / 2, y_shaft, z_shaft))
        .rotate(shaft_axis, servo_deg)
    )
    lid_p = bin_lid_raw.part.rotate(hinge_axis, lid_deg)
    bracket_p = (
        lid_slot_bracket_local.part
        .rotate(Axis.Y, -90)
        .rotate(Axis.X, -90)
        .translate((x_bracket_face, 0, z_hinge))
        .rotate(hinge_axis, lid_deg)
    )
    strip_p = (
        lid_clamp_strip_local.part
        .rotate(Axis.Y, -90)
        .rotate(Axis.X, -90)
        .translate((x_bracket_face, 0, z_hinge))
        .rotate(hinge_axis, lid_deg)
    )
    lid_screws_p = (
        dummy_lid_screws_local.part
        .rotate(Axis.Y, -90)
        .rotate(Axis.X, -90)
        .translate((x_bracket_face, 0, z_hinge))
        .rotate(hinge_axis, lid_deg)
    )
    return lid_deg, lid_p, arm_p, bracket_p, strip_p, lid_screws_p

# 計算 5 件式薄壁總重量
pla_density = 0.00124
vols = [
    servo_clamp_mount.part.volume,
    wall_clamp_plate.part.volume,
    push_arm_local.part.volume,
    lid_slot_bracket_local.part.volume,
    lid_clamp_strip_local.part.volume,
]
weights = [v * pla_density for v in vols]
print(f"預估耗材總重(100%實心): 夾座 {weights[0]:.1f}g + 桶背板 {weights[1]:.1f}g + 推桿 {weights[2]:.1f}g + 滑槽 {weights[3]:.1f}g + 蓋壓條 {weights[4]:.1f}g = 合計 {sum(weights):.1f}g")

# =====================================================================
# 9. 視覺化呈現
# =====================================================================
if RUN_ANIMATION:
    sweep = list(range(int(theta_closed), int(theta_open_90) + 1, 15))
    for deg in sweep + sweep[-2::-1]:
        lid_deg, lid_p, arm_p, bracket_p, strip_p, lid_screws_p = build_pose(deg)
        show(
            bin_body.part, lid_p, servo_clamp_mount.part, wall_clamp_plate.part,
            dummy_sg90.part, dummy_wall_screws.part, arm_p, bracket_p, strip_p, lid_screws_p,
            names=["紙箱", f"上蓋({lid_deg:.0f}°)", "1_薄壁SG90夾座", "1B_桶壁背板", "SG90", "M3x12螺絲(壁)", "2_薄壁加強推桿", "3_加強L型滑槽", "3B_上蓋壓條", "M3x12螺絲(蓋)"],
            colors=["#C8A27A", "#D9B38C", "#FFB300", "#FFA000", "#1E88E5", "#90A4AE", "#FF5722", "#43A047", "#2E7D32", "#90A4AE"],
            alphas=[0.20, 0.28, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0],
            reset_camera=Camera.KEEP,
        )
        time.sleep(0.15)
else:
    lid_deg, lid_p, arm_p, bracket_p, strip_p, lid_screws_p = build_pose(SERVO_ANGLE)
    objs = [
        bin_body.part, lid_p, servo_clamp_mount.part, wall_clamp_plate.part,
        dummy_sg90.part, dummy_wall_screws.part, arm_p, bracket_p, strip_p, lid_screws_p,
    ]
    names = [
        "參考_紙箱本體(32x28x26cm)",
        f"參考_紙板上蓋(目前 {lid_deg:.1f}°)",
        "1_薄壁圓角SG90夾座(列印)",
        "1B_桶壁M3夾緊背板(列印)",
        "參考_SG90馬達",
        "參考_M3x12mm螺絲(桶壁)",
        "2_薄壁加強筋推桿(列印)",
        "3_加強肋L型鑰匙孔滑槽(列印)",
        "3B_上蓋M3夾緊壓條(列印)",
        "參考_M3x12mm螺絲(上蓋)",
    ]
    colors = [
        "#C8A27A", "#D9B38C", "#FFB300", "#FFA000",
        "#1E88E5", "#90A4AE", "#FF5722", "#43A047", "#2E7D32", "#90A4AE",
    ]
    alphas = [0.20, 0.28, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0]

    if SHOW_GHOST_LIMITS:
        _, lid_0, arm_0, brk_0, _, _ = build_pose(theta_closed)
        _, lid_90, arm_90, brk_90, _, _ = build_pose(theta_open_90)
        objs.extend([lid_0, arm_0, brk_0, lid_90, arm_90, brk_90])
        names.extend([
            "殘影_0°全關_上蓋", "殘影_0°全關_推桿", "殘影_0°全關_滑槽",
            "殘影_90°全開_上蓋", "殘影_90°全開_推桿", "殘影_90°全開_滑槽",
        ])
        colors.extend(["#29B6F6", "#29B6F6", "#29B6F6", "#66BB6A", "#66BB6A", "#66BB6A"])
        alphas.extend([0.10, 0.22, 0.22, 0.10, 0.22, 0.22])

    show(*objs, names=names, colors=colors, alphas=alphas)

# =====================================================================
# 10. 自動匯出 5 個薄壁、圓角、100% 免支撐 STL 檔
# =====================================================================
export_stl(servo_clamp_mount.part.rotate(Axis.X, 180), "1_sg90_thin_mount.stl")
export_stl(wall_clamp_plate.part.rotate(Axis.Y, 90), "1b_wall_clamp_plate.stl")
export_stl(push_arm_local.part, "2_thin_ribbed_arm.stl")
export_stl(lid_slot_bracket_local.part, "3_thin_gusset_slot_bracket.stl")
export_stl(lid_clamp_strip_local.part.rotate(Axis.X, 90), "3b_lid_clamp_strip.stl")