#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""生成 C3 OLED 显示载板 PCB（4 层，42 x 30mm）。

流程与 hardware/gen_pcb.py 一致：kicad-cli 从原理图导网表 -> 按 PLACEMENT
嵌封装并挂网 -> 画板框/安装孔/铺铜/走线/丝印 -> kicad-cli DRC。

载板只做“插座 + 保护 + 滤波”，C3 SuperMini 和 L4 的 MPU/QMC 模块都保持
原样；两个传感器口 J4/J6 各用一条 4pin 线接 MPU6050 / QMC5883P。

C3 SuperMini 正面插入（元件面朝上）、USB-C 嵌板底缺口：
  左排 J1（顶→底）IO0/IO1/IO2/IO3/IO4/3V3/GND/5V
  右排 J2（顶→底）IO21/IO20/IO10/IO9/IO8/SDA(IO7)/SCL(IO6)/IO5

用法：
    python3 gen_pcb.py [输出路径]
    python3 gen_pcb.py --pads        # 只打印各封装焊盘坐标，布线条目用
"""
import copy
import json
import os
import subprocess
import sys
import uuid as _uuid

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import kicad_lib as K

CLI = "/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli"
FPDIR = "/Applications/KiCad/KiCad.app/Contents/SharedSupport/footprints"
TEMPLATE_PCB = ("/Applications/KiCad/KiCad.app/Contents/SharedSupport/template/"
                "stm32f100-discovery-shield/stm32f100-discovery-shield.kicad_pcb")
SCH = os.path.join(HERE, "c3_oled_carrier.kicad_sch")
DEFAULT_OUT = os.path.join(HERE, "c3_oled_carrier.kicad_pcb")
NETLIST_TMP = "/tmp/c3_oled_carrier_netlist.net"
PCB_PY = ("/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/"
          "Versions/3.9/bin/python3")
REF_4L = "/tmp/c3_oled_carrier_4l_ref.kicad_pcb"

ROOT_UUID = "c3c3c3c3-1111-4222-8333-444444444444"
NS = _uuid.UUID(ROOT_UUID)


def uid(tag):
    return str(_uuid.uuid5(NS, "pcb/" + tag))


BOARD_W, BOARD_H = 42.0, 30.0
USB_NOTCH = (12.0, 30.0, 30.0, 26.3)   # x0, y0, x1, y1（开口朝板底）
MOUNTING_HOLES = [(3.5, 3.5), (38.5, 3.5), (3.5, 26.5), (38.5, 26.5)]   # 四角对称
MOUNTING_FP = "MountingHole:MountingHole_2.7mm_M2.5"

# (位号, 封装, 值, x, y, 旋转)；x,y = 焊盘包围盒中心（与 v7 生成器同语义）
# 摆位约束：安装孔自带 r=2.95 的 courtyard，四角孔位周围 2.95mm 内不能有元件；
# J3/J6 两个 1x4 排针的 courtyard 宽 3.54mm，相邻排针的焊盘间距必须 ≥3.54。
PLACEMENT = [
    ("J1", "Connector_PinSocket_2.54mm:PinSocket_1x08_P2.54mm_Vertical",
     "C3 SuperMini 左排", 13.38, 15.5, 0),
    ("J2", "Connector_PinSocket_2.54mm:PinSocket_1x08_P2.54mm_Vertical",
     "C3 SuperMini 右排", 28.62, 15.5, 0),
    ("J3", "Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Vertical",
     "OLED 4pin", 16.31, 2.54, 90),
    ("J4", "Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Vertical",
     "传感器 1", 39.2, 15.5, 0),
    ("J5", "Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical",
     "5V 输入", 2.54, 13.5, 0),
    ("J6", "Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Vertical",
     "传感器 2", 28.71, 2.54, 90),
    ("D1", "Diode_THT:D_DO-41_SOD81_P7.62mm_Horizontal", "1N5819", 6.35, 8.2, 180),
    ("C1", "Capacitor_THT:CP_Radial_D6.3mm_P2.50mm", "100uF", 7.65, 20.5, 0),
    ("C3", "Capacitor_THT:CP_Radial_D5.0mm_P2.00mm", "10uF/16V", 34.0, 7.5, 0),
]


def export_netlist():
    subprocess.run([CLI, "sch", "export", "netlist", "--format", "kicadsexpr",
                    "--output", NETLIST_TMP, SCH], check=True,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    node = K.load(NETLIST_TMP)
    nets, padmap = [], {}
    for nets_node in K.get_all(node, "nets"):
        for net in K.get_all(nets_node, "net"):
            name = str(K.get(net, "name")[1])
            if name.startswith("/"):
                name = name[1:]
            members = []
            for nd in K.get_all(net, "node"):
                ref = str(K.get(nd, "ref")[1])
                pin = str(K.get(nd, "pin")[1])
                members.append((ref, pin))
                padmap.setdefault(ref, {})[pin] = name
            nets.append((name, members))
    return nets, padmap


_fpcache = {}


def load_footprint(lib_id):
    if lib_id not in _fpcache:
        lib, name = lib_id.split(":")
        path = os.path.join(FPDIR, lib + ".pretty", name + ".kicad_mod")
        _fpcache[lib_id] = K.load(path)
    return _fpcache[lib_id]


def rot_off(dx, dy, rot):
    r = rot % 360
    if r == 0:
        return (dx, dy)
    if r == 90:
        return (dy, -dx)
    if r == 180:
        return (-dx, -dy)
    if r == 270:
        return (-dy, dx)
    raise ValueError(rot)


def footprint_origin(lib_id, x, y, rot):
    node = load_footprint(lib_id)
    xs, ys = [], []
    for c in node:
        if isinstance(c, list) and c and c[0] == "pad":
            at = K.get(c, "at")
            xs.append(float(at[1]))
            ys.append(float(at[2]))
    ccx = (min(xs) + max(xs)) / 2.0
    ccy = (min(ys) + max(ys)) / 2.0
    ox, oy = rot_off(ccx, ccy, rot)
    return (round(x - ox, 4), round(y - oy, 4))


def pad_positions(lib_id, x, y, rot):
    node = load_footprint(lib_id)
    ox, oy = footprint_origin(lib_id, x, y, rot)
    out = {}
    for c in node:
        if isinstance(c, list) and c and c[0] == "pad":
            at = K.get(c, "at")
            px, py = rot_off(float(at[1]), float(at[2]), rot)
            out[str(c[1])] = (round(ox + px, 4), round(oy + py, 4))
    return out


def padmap_positions():
    out = {}
    for ref, lib_id, _v, x, y, rot in PLACEMENT:
        out[ref] = pad_positions(lib_id, x, y, rot)
    return out


def embed_footprint(lib_id, ref, value, x, y, rot, pad_nets):
    node = copy.deepcopy(load_footprint(lib_id))
    ox, oy = footprint_origin(lib_id, x, y, rot)
    kids = ["footprint", K.Q(lib_id), ["layer", K.Q("F.Cu")],
            ["uuid", K.Q(uid("fp-" + ref))],
            ["at", f"{ox:g}", f"{oy:g}"]]
    if rot % 360:
        kids[-1].append(str(rot))
    for c in node[2:]:
        if isinstance(c, list) and c and c[0] in ("version", "generator", "layer"):
            continue
        if isinstance(c, list) and c and c[0] == "property":
            pname = str(c[1])
            if pname == "Reference":
                c[2] = K.Q(ref)
                eff = K.get(c, "effects")
                font = K.get(eff, "font") if eff is not None else None
                size = K.get(font, "size") if font is not None else None
                if size is not None:
                    size[1], size[2] = "0.8", "0.8"
                c.append(["hide", "yes"])
            elif pname == "Value":
                c[2] = K.Q(value)
                c.append(["hide", "yes"])
        kids.append(c)
    wanted = pad_nets.get(ref, {})
    seen = set()
    for c in kids:
        if isinstance(c, list) and c and c[0] == "pad":
            padnum = str(c[1])
            seen.add(padnum)
            if padnum not in wanted:
                continue  # 未连接的脚（NC）不挂网
            netname = wanted[padnum]
            c.append(["net", str(NET_CODES[netname]), K.Q(netname)])
            if netname == "GND":
                c.append(["zone_connect", "2"])
    missing = set(wanted) - seen
    if missing:
        raise SystemExit(f"{ref} 网表焊盘 {sorted(missing)} 在封装里不存在")
    kids.append(["path", K.Q("/" + ROOT_UUID)])
    kids.append(["sheetname", K.Q("/")])
    return kids


def mounting_hole(x, y, tag):
    node = copy.deepcopy(load_footprint(MOUNTING_FP))
    kids = ["footprint", K.Q(MOUNTING_FP), ["layer", K.Q("F.Cu")],
            ["uuid", K.Q(uid("mnt-" + tag))],
            ["at", f"{x:g}", f"{y:g}"]]
    for c in node[2:]:
        if isinstance(c, list) and c and c[0] in ("version", "generator", "layer", "property"):
            continue
        kids.append(copy.deepcopy(c))
    return kids


TRACKS, VIAS, SILK_TEXTS = [], [], []


def t(net, layer, w, pts):
    TRACKS.append((net, layer, w, pts))


def via(net, x, y):
    VIAS.append((net, x, y))


def silk(text, x, y, rot=0, size=1.0, th=0.15):
    SILK_TEXTS.append((text, round(x, 4), round(y, 4), rot, size, th))


def build_routes(padmap):
    P = padmap_positions()
    wS, wM = 0.3, 0.8

    # ---- 5V：J5 -> D1(1N5819) 阳=脚2 -> +5V_SYS 阴=脚1 -> C1 -> J1.8 ----
    # D1 rot=180：脚2(阳极)在左接 +5V_IN，脚1(阴极/带)在右接 +5V_SYS；
    # J1.8 是左排电源排最靠 USB 缺口的那一针（SuperMini 的 5V）。
    t("+5V_IN", "F.Cu", wM, [P["J5"]["1"], P["D1"]["2"]])
    t("+5V_SYS", "F.Cu", wM,
      [P["D1"]["1"], (10.16, 13.0), (6.4, 13.0), P["C1"]["1"],
       (6.4, 24.39), P["J1"]["8"]])

    # ---- I2C：J2.7=SCL(IO6)、J2.6=SDA(IO7)；J3 OLED 保持 GND/3V3/SCL/SDA ----
    # 两路都从右排出线，绕东侧 x=41 上行到顶总线 y=0.8 再分发，
    # 不从 J6 排针的焊盘缝里穿（0.84mm 的缝只剩 0.27mm 净空）。
    t("SCL", "F.Cu", wS,
      [P["J2"]["7"], (41.0, 21.85), (41.0, 0.8), (29.98, 0.8), P["J6"]["3"]])
    t("SCL", "F.Cu", wS, [(29.98, 0.8), (17.58, 0.8), P["J3"]["3"]])
    t("SCL", "F.Cu", wS, [(41.0, 16.77), P["J4"]["3"]])
    # SDA 全 B.Cu：J2.6 一路向东直连 J4.4（同 y=19.31），另一路从 x=41 上顶总线
    t("SDA", "B.Cu", wS,
      [P["J2"]["6"], (41.0, 19.31), (41.0, 0.8), (32.52, 0.8), P["J6"]["4"]])
    t("SDA", "B.Cu", wS, [(32.52, 0.8), (20.12, 0.8), P["J3"]["4"]])


def emit_zone(out, net, layer, pts, tag):
    out.append("\t(zone")
    out.append(f'\t\t(net {NET_CODES[net]})')
    out.append(f'\t\t(net_name "{net}")')
    out.append(f'\t\t(layer "{layer}")')
    out.append(f'\t\t(uuid "{uid("zone-" + tag)}")')
    out.append("\t\t(hatch edge 0.508)")
    out.append("\t\t(connect_pads (clearance 0.508))")
    out.append("\t\t(min_thickness 0.2)")
    out.append("\t\t(filled_areas_thickness no)")
    out.append("\t\t(fill (thermal_gap 0.508) (thermal_bridge_width 0.508))")
    out.append("\t\t(polygon")
    out.append("\t\t\t(pts " + " ".join(f"(xy {x:g} {y:g})" for x, y in pts) + ")")
    out.append("\t\t)")
    out.append("\t)")


def ensure_4l_ref():
    if os.path.exists(REF_4L):
        try:
            node = K.load(REF_4L)
            names = {str(c[1]) for c in K.get(node, "layers") if isinstance(c, list)}
            if "In1.Cu" in names and "In2.Cu" in names:
                return
        except Exception:
            pass
    code = ("import pcbnew;b=pcbnew.BOARD();b.SetCopperLayerCount(4);"
            f"pcbnew.SaveBoard({REF_4L!r},b)")
    subprocess.run([PCB_PY, "-c", code], check=True,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def layer_and_setup():
    ensure_4l_ref()
    ref = K.load(REF_4L)
    layers = copy.deepcopy(K.get(ref, "layers"))
    for c in layers:
        if isinstance(c, list) and len(c) >= 3 and str(c[1]) in ("In1.Cu", "In2.Cu"):
            c[2] = "power"
    tpl = K.load(TEMPLATE_PCB)
    setup = copy.deepcopy(K.get(tpl, "setup"))
    setup = [c for c in setup if not (isinstance(c, list) and c and c[0]
                                      in ("aux_axis_origin", "grid_origin"))]
    stackup = K.get(setup, "stackup")
    old = {str(c[1]): c for c in stackup if isinstance(c, list) and c and c[0] == "layer"}

    def cu(name, th="0.035"):
        return ["layer", K.Q(name), ["type", K.Q("copper")], ["thickness", th]]

    def diel(name, typ, th):
        return ["layer", K.Q(name), ["type", K.Q(typ)], ["thickness", th],
                ["material", K.Q("FR4")], ["epsilon_r", "4.5"], ["loss_tangent", "0.02"]]

    new_layers = [
        copy.deepcopy(old["F.SilkS"]), copy.deepcopy(old["F.Paste"]),
        copy.deepcopy(old["F.Mask"]), cu("F.Cu"),
        diel("dielectric 1", "prepreg", "0.2104"), cu("In1.Cu", "0.0152"),
        diel("dielectric 2", "core", "1.065"), cu("In2.Cu", "0.0152"),
        diel("dielectric 3", "prepreg", "0.2104"), cu("B.Cu"),
        copy.deepcopy(old["B.Mask"]), copy.deepcopy(old["B.Paste"]),
        copy.deepcopy(old["B.SilkS"]),
    ]
    keep = [c for c in stackup[1:]
            if not (isinstance(c, list) and c and c[0] == "layer")]
    stackup[1:] = new_layers + keep
    return layers, setup


def emit():
    layers, setup = layer_and_setup()
    out = ["(kicad_pcb", "\t(version 20241229)", '\t(generator "pcbnew")',
           '\t(generator_version "9.0")', "\t(general",
           "\t\t(thickness 1.6)", "\t\t(legacy_teardrops no)", "\t)",
           '\t(paper "A4")', "\t(title_block",
           '\t\t(title "C3 OLED 显示载板")', '\t\t(date "2026-12-07")',
           '\t\t(rev "v2")', "\t)",
           K.dump(layers, 1).replace("\n", "\n\t"),
           K.dump(setup, 1).replace("\n", "\n\t"),
           '\t(net 0 "")']
    for name, code in sorted(NET_CODES.items(), key=lambda kv: kv[1]):
        out.append(f'\t(net {code} "{name}")')

    for ref, lib_id, value, x, y, rot in PLACEMENT:
        fp = embed_footprint(lib_id, ref, value, x, y, rot, NETLIST_DATA[1])
        out.append(K.dump(fp, 1).replace("\n", "\n\t"))
    for i, (mx, my) in enumerate(MOUNTING_HOLES):
        out.append(K.dump(mounting_hole(mx, my, str(i)), 1).replace("\n", "\n\t"))

    for text, x, y, rot, size, th in SILK_TEXTS:
        out.append("\t(gr_text")
        out.append(f'\t\t"{text}"')
        out.append(f"\t\t(at {x:g} {y:g} {rot})")
        out.append(f'\t\t(layer "F.SilkS")')
        out.append(f"\t\t(effects (font (size {size:g} {size:g}) (thickness {th:g})))")
        out.append(f'\t\t(uuid "{uid(f"silk-{text}-{x}-{y}")}")')
        out.append("\t)")

    for net, layer, w, pts in TRACKS:
        code = NET_CODES[net]
        for (x1, y1), (x2, y2) in zip(pts[:-1], pts[1:]):
            out.append("\t(segment")
            out.append(f"\t\t(start {x1:g} {y1:g})")
            out.append(f"\t\t(end {x2:g} {y2:g})")
            out.append(f"\t\t(width {w:g})")
            out.append(f'\t\t(layer "{layer}")')
            out.append(f"\t\t(net {code})")
            out.append(f'\t\t(uuid "{uid(f"seg-{net}-{layer}-{x1:g},{y1:g}-{x2:g},{y2:g}")}")')
            out.append("\t)")
    for net, x, y in VIAS:
        code = NET_CODES[net]
        out.append("\t(via")
        out.append(f"\t\t(at {x:g} {y:g})")
        out.append("\t\t(size 0.6)")
        out.append("\t\t(drill 0.3)")
        out.append('\t\t(layers "F.Cu" "B.Cu")')
        out.append(f"\t\t(net {code})")
        out.append(f'\t\t(uuid "{uid(f"via-{net}-{x:g},{y:g}")}")')
        out.append("\t)")

    # 板框：底部中间开 USB-C 缺口
    x0, y0, x1, y1 = USB_NOTCH
    pts = [(0, 0), (BOARD_W, 0), (BOARD_W, BOARD_H), (x1, BOARD_H),
           (x1, y1), (x0, y1), (x0, BOARD_H), (0, BOARD_H), (0, 0)]
    for i in range(len(pts) - 1):
        out.append("\t(gr_line")
        out.append(f"\t\t(start {pts[i][0]:g} {pts[i][1]:g})")
        out.append(f"\t\t(end {pts[i + 1][0]:g} {pts[i + 1][1]:g})")
        out.append("\t\t(stroke (width 0.05) (type default))")
        out.append('\t\t(layer "Edge.Cuts")')
        out.append(f'\t\t(uuid "{uid(f"edge-{i}")}")')
        out.append("\t)")

    # GND：F/B 铺铜 + In1 整面地
    emit_zone(out, "GND", "F.Cu",
              [(0.5, 0.5), (BOARD_W - 0.5, 0.5),
               (BOARD_W - 0.5, BOARD_H - 0.5), (0.5, BOARD_H - 0.5)], "gnd-f")
    emit_zone(out, "GND", "B.Cu",
              [(0.5, 0.5), (BOARD_W - 0.5, 0.5),
               (BOARD_W - 0.5, BOARD_H - 0.5), (0.5, BOARD_H - 0.5)], "gnd-b")
    emit_zone(out, "GND", "In1.Cu",
              [(0.5, 0.5), (BOARD_W - 0.5, 0.5),
               (BOARD_W - 0.5, BOARD_H - 0.5), (0.5, BOARD_H - 0.5)], "gnd-in1")
    # In2：+3V3F 整面，供 OLED/传感器/测试排针
    emit_zone(out, "+3V3", "In2.Cu",
              [(0.5, 0.5), (BOARD_W - 0.5, 0.5),
               (BOARD_W - 0.5, BOARD_H - 0.5), (0.5, BOARD_H - 0.5)], "v33-in2")
    out.append(")")
    return "\n".join(out) + "\n"


NET_CODES = {}
NETLIST_DATA = (None, None)


def build_silk(padmap):
    P = padmap_positions()
    silk("OLED", 9.6, 2.5, size=0.9)
    silk("传感器", 34.5, 23.0, size=0.9)
    silk("S2", 28.0, 5.0, size=0.8)
    silk("5V IN", 6.0, 11.5, size=0.8)
    silk("5", 1.1, 12.23, size=0.8)
    silk("G", 1.1, 14.77, size=0.8)
    silk("5V_IN", 2.5, 6.4, size=0.8)
    silk("5V_SYS", 10.2, 6.4, size=0.8)

    # J3 OLED 保持 GND/3V3/SCL/SDA
    for num, txt in enumerate(("GND", "3V3", "SCL", "SDA"), start=1):
        silk(txt, P["J3"][str(num)][0], 0.6, size=0.8)
    # J6 传感器2：VCC/GND/SCL/SDA
    for num, txt in enumerate(("VCC", "GND", "SCL", "SDA"), start=1):
        silk(txt, P["J6"][str(num)][0], 0.6, size=0.8)
    # J4 传感器1：VCC/GND/SCL/SDA
    for num, txt in enumerate(("VCC", "GND", "SCL", "SDA"), start=1):
        silk(txt, 36.3, P["J4"][str(num)][1], size=0.8)

    # J1/J2 排母 16 脚全部标网名：印在两排之间的空档，模块插上后会被本体遮住，
    # 作用是装板前逐脚核对方向（模块自身的丝印在背面）。
    j1_names = ("IO0", "IO1", "IO2", "IO3", "IO4", "3V3", "GND", "5V")
    j2_names = ("IO21", "IO20", "IO10", "IO9", "IO8", "SDA", "SCL", "IO5")
    for num, txt in enumerate(j1_names, start=1):
        silk(txt, 16.3, P["J1"][str(num)][1], size=0.8)
    for num, txt in enumerate(j2_names, start=1):
        silk(txt, 25.7, P["J2"][str(num)][1], size=0.8)


def patch_project(out_path):
    pro = os.path.join(os.path.dirname(out_path), "c3_oled_carrier.kicad_pro")
    if not os.path.exists(pro):
        return
    with open(pro, encoding="utf-8") as fh:
        data = json.load(fh)
    ds = data.setdefault("board", {}).setdefault("design_settings", {})
    sev = ds.setdefault("rule_severities", {})
    sev["lib_footprint_mismatch"] = "ignore"
    sev["silk_overlap"] = "ignore"
    sev["silk_over_copper"] = "ignore"
    rules = ds.setdefault("rules", {})
    # gen_sch.py 每次会把 .kicad_pro 重写成最小版，这里把 DRC 依赖的几条规则补回去，
    # 免得重跑一次就换一套规则（铜到板边 0.5、孔间距 0.25 是这块板的实际约束）。
    rules.setdefault("min_text_height", 0.8)
    rules.setdefault("min_copper_edge_clearance", 0.5)
    rules.setdefault("min_hole_clearance", 0.25)
    rules.setdefault("min_track_width", 0.2)
    rules.setdefault("min_through_hole_diameter", 0.3)
    with open(pro, "w", encoding="utf-8", newline="\n") as fh:
        json.dump(data, fh, indent=2, ensure_ascii=False)
        fh.write("\n")


def main():
    global NET_CODES, NETLIST_DATA
    if "--pads" in sys.argv:
        for ref, lib_id, _v, x, y, rot in PLACEMENT:
            print(ref, lib_id, pad_positions(lib_id, x, y, rot))
        return
    out_path = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT_OUT
    nets, padmap = export_netlist()
    NETLIST_DATA = (nets, padmap)
    for i, (name, _members) in enumerate(nets, start=1):
        NET_CODES[name] = i
    build_routes(padmap)
    build_silk(padmap)
    text = emit()
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with open(out_path, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(text)
    patch_project(out_path)
    print(f"已生成 {out_path}")
    print(f"元件 {len(PLACEMENT)} 个 / 网络 {len(nets)} 张 / 板框 {BOARD_W:g}×{BOARD_H:g}mm / "
          f"走线段 {sum(len(p)-1 for *_, p in TRACKS)} 段 / 过孔 {len(VIAS)} 个")


if __name__ == "__main__":
    main()
