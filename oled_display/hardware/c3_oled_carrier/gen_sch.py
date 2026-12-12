#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""生成 C3 OLED 显示载板原理图（KiCad 9 格式，KiCad 10 可直接打开）。

载板定位：C3 SuperMini 不直接飞线，插在这块板上；OLED、MPU6050/QMC5883P
的 4pin 传感器线、5V 输入、UART 调试口都从板上走。C3 仍跑现有
oled_display 固件，GPIO 6/7 是 I2C，GPIO 20/21 是 UART，引脚定义不改。

坐标全部落在 1.27mm 网格；uuid 用 uuid5 从固定种子派生，重跑 diff 干净。
"""
import copy
import os
import sys
import uuid as _uuid

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import kicad_lib as K

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_OUT = os.path.join(HERE, "c3_oled_carrier.kicad_sch")
SYMDIR = "/Applications/KiCad/KiCad.app/Contents/SharedSupport/symbols"
LIBFILES = {
    "Connector_Generic": "Connector_Generic.kicad_sym",
    "Device": "Device.kicad_sym",
    "power": "power.kicad_sym",
}

PROJECT = "c3_oled_carrier"
ROOT_UUID = "c3c3c3c3-1111-4222-8333-444444444444"
NS = _uuid.UUID(ROOT_UUID)

TITLE = "C3 OLED 显示载板"
DATE = "2026-12-07"
REV = "v2"
PAPER = "A4"


def uid(tag):
    return str(_uuid.uuid5(NS, tag))


def g(v):
    n = round(float(v) / 1.27)
    snapped = n * 1.27
    assert abs(snapped - float(v)) < 1e-6, f"坐标 {v} 不在 1.27 网格上"
    return round(snapped, 4)


def f(v):
    s = f"{float(v):.4f}".rstrip("0").rstrip(".")
    return s if s else "0"


_libcache = {}


def _lib(name):
    if name not in _libcache:
        _libcache[name] = K.load(os.path.join(SYMDIR, LIBFILES[name]))
    return _libcache[name]


def _symbol_node(lib_id):
    lib, name = lib_id.split(":")
    return K.resolve_symbol(_lib(lib), name)


def lib_symbol_text(lib_id):
    node = copy.deepcopy(_symbol_node(lib_id))
    node[1] = K.Q(lib_id)
    text = K.dump(node, 1)
    return "\n".join("  " + line for line in text.splitlines())


def lib_pins(lib_id):
    node = _symbol_node(lib_id)
    pins = {}
    for unit in K.get_all(node, "symbol"):
        for p in K.get_all(unit, "pin"):
            num = K.get(p, "number")[1]
            at = K.get(p, "at")
            pins[num] = (float(at[1]), -float(at[2]))
    return pins


def lib_prop_off(lib_id, prop):
    node = _symbol_node(lib_id)
    for p in K.get_all(node, "property"):
        if p[1] == prop:
            at = K.get(p, "at")
            return (float(at[1]), -float(at[2]))
    return (0.0, 0.0)


def lib_desc(lib_id):
    node = _symbol_node(lib_id)
    for p in K.get_all(node, "property"):
        if p[1] == "Description":
            return str(p[2])
    return ""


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


WIRES, LABELS, NCS, JUNCTIONS, TEXTS, SYMBOLS = [], [], [], [], [], []


def add_wire(x1, y1, x2, y2, tag):
    x1, y1, x2, y2 = g(x1), g(y1), g(x2), g(y2)
    assert (x1, y1) != (x2, y2), f"零长导线 {tag}"
    WIRES.append((x1, y1, x2, y2, tag))


def add_label(name, x, y, justify):
    LABELS.append((name, g(x), g(y), justify))


def add_nc(x, y, tag):
    NCS.append((g(x), g(y), tag))


def add_text(text, x, y):
    TEXTS.append((text, g(x), g(y)))


def place(ref, lib_id, value, at, rot=0, fp="", props=None, hide_ref=False,
          hide_value=False):
    inst = {
        "ref": ref, "lib": lib_id, "value": value, "at": (g(at[0]), g(at[1])),
        "rot": rot, "fp": fp, "props": props or {}, "hide_ref": hide_ref,
        "hide_value": hide_value, "pins": lib_pins(lib_id),
    }
    SYMBOLS.append(inst)
    return inst


def pin_pos(inst, num):
    dx, dy = inst["pins"][str(num)]
    rx, ry = rot_off(dx, dy, inst["rot"])
    return (round(inst["at"][0] + rx, 4), round(inst["at"][1] + ry, 4))


def stub_label(inst, num, direction, net, length=5.08):
    x, y = pin_pos(inst, num)
    if direction == "left":
        end, just = (x - length, y), "right"
    elif direction == "right":
        end, just = (x + length, y), "left"
    elif direction == "up":
        end, just = (x, y - length), "left"
    elif direction == "down":
        end, just = (x, y + length), "left"
    else:
        raise ValueError(direction)
    add_wire(x, y, end[0], end[1], f"{inst['ref']}-p{num}-stub")
    add_label(net, end[0], end[1], just)


def pin_label(inst, num, net, justify):
    x, y = pin_pos(inst, num)
    add_label(net, x, y, justify)


# ---------------------------------------------------------------- 图纸内容

# SuperMini 两排 1x8。丝印（背面、USB-C 朝上）：
#   左排 5V/GND/3V3/IO4/IO3/IO2/IO1/IO0，右排 IO5/IO6/IO7/IO8/IO9/IO10/IO20/IO21。
# 元件面（正面）朝上看是左右镜像；模块插在载板正面、USB-C 嵌入板底缺口，
# 相当于在正面视图基础上再转 180°（USB 从顶部到底部），最终落到载板上：
#   J1 左排（顶→底）：IO0/IO1/IO2/IO3/IO4/3V3/GND/5V
#   J2 右排（顶→底）：IO21/IO20/IO10/IO9/IO8/SDA(IO7)/SCL(IO6)/IO5
# 装板前再用实物丝印核对一次，别插反。
J1_NETS = {6: "+3V3", 7: "GND", 8: "+5V_SYS"}
J1_NC = (1, 2, 3, 4, 5)
J2_NETS = {6: "SDA", 7: "SCL"}
J2_NC = (1, 2, 3, 4, 5, 8)

J3_NETS = {1: "GND", 2: "+3V3", 3: "SCL", 4: "SDA"}   # OLED
J4_NETS = {1: "+3V3", 2: "GND", 3: "SCL", 4: "SDA"}   # MPU/QMC：VCC/GND/SCL/SDA
J5_NETS = {1: "+5V_IN", 2: "GND"}                       # 5V 输入


def build():
    # ---- SuperMini 两排针座（rot180：引脚在右侧，标签向右） ----
    j1 = place("J1", "Connector_Generic:Conn_01x08", "C3 SuperMini 左排",
               (63.5, 50.8), rot=180,
               fp="Connector_PinSocket_2.54mm:PinSocket_1x08_P2.54mm_Vertical",
               props={"Reference": (-2.54, -3.81, "right"),
                      "Value": (0, 15.24, None)})
    for num, net in J1_NETS.items():
        stub_label(j1, num, "right", net)
    for num in J1_NC:
        add_nc(*pin_pos(j1, num), f"J1-{num}")

    j2 = place("J2", "Connector_Generic:Conn_01x08", "C3 SuperMini 右排",
               (63.5, 88.9), rot=180,
               fp="Connector_PinSocket_2.54mm:PinSocket_1x08_P2.54mm_Vertical",
               props={"Reference": (-2.54, -3.81, "right"),
                      "Value": (0, 15.24, None)})
    for num, net in J2_NETS.items():
        stub_label(j2, num, "right", net)
    for num in J2_NC:
        add_nc(*pin_pos(j2, num), f"J2-{num}")

    # ---- 外设接口 ----
    j3 = place("J3", "Connector_Generic:Conn_01x04", "OLED 4pin",
               (215.9, 50.8), fp="Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Vertical",
               props={"Reference": (2.54, -3.81, "left"),
                      "Value": (0, 10.16, None)})
    for num, net in J3_NETS.items():
        stub_label(j3, num, "left", net)

    j4 = place("J4", "Connector_Generic:Conn_01x04", "传感器 4pin",
               (215.9, 88.9), fp="Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Vertical",
               props={"Reference": (2.54, -3.81, "left"),
                      "Value": (0, 10.16, None)})
    for num, net in J4_NETS.items():
        stub_label(j4, num, "left", net)

    j6 = place("J6", "Connector_Generic:Conn_01x04", "传感器 2",
               (215.9, 170.18), fp="Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Vertical",
               props={"Reference": (2.54, -3.81, "left"),
                      "Value": (0, 10.16, None)})
    for num, net in J4_NETS.items():
        stub_label(j6, num, "left", net)

    j5 = place("J5", "Connector_Generic:Conn_01x02", "5V 输入",
               (63.5, 125.73), rot=180,
               fp="Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical",
               props={"Reference": (-2.54, -3.81, "right"),
                      "Value": (0, 8.89, None)})
    for num, net in J5_NETS.items():
        stub_label(j5, num, "right", net)

    # ---- 5V 防倒灌：J5 -> D1 -> +5V_SYS ----
    d1 = place("D1", "Device:D_Schottky", "1N5819", (127.0, 127.0), rot=90,
               fp="Diode_THT:D_DO-41_SOD81_P7.62mm_Horizontal",
               props={"Reference": (0, -3.81, None), "Value": (0, 3.81, None)})
    pin_label(d1, "1", "+5V_SYS", "right")
    pin_label(d1, "2", "+5V_IN", "left")

    c1 = place("C1", "Device:C_Polarized", "100uF/10V", (157.48, 127.0), rot=90,
               fp="Capacitor_THT:CP_Radial_D6.3mm_P2.50mm",
               props={"Reference": (0, -5.08, None), "Value": (0, 5.08, None)})
    pin_label(c1, "1", "+5V_SYS", "right")
    pin_label(c1, "2", "GND", "right")

    c3 = place("C3", "Device:C", "10uF/16V", (142.24, 160.02), rot=90,
               fp="Capacitor_THT:CP_Radial_D5.0mm_P2.00mm",
               props={"Reference": (0, -3.81, None), "Value": (0, 3.81, None)})
    pin_label(c3, "1", "+3V3", "right")
    pin_label(c3, "2", "GND", "right")

    # I2C 上拉不放在载板上：OLED 模块和 GY-521/QMC 模块自带，避免并联过强。
    # 若某天换了不带拉挽的裸传感器，再在 J4 的 SDA/SCL 上补 4.7k 即可。

    # ---- PWR_FLAG：让 ERC 认可 5V/3V3/GND 有驱动源 ----
    for i, (net, x, y) in enumerate((("+5V_SYS", 100.33, 127.0),
                                     ("+3V3", 100.33, 160.02),
                                     ("GND", 100.33, 193.04)), start=1):
        flg = place(f"#FLG0{i}", "power:PWR_FLAG", "PWR_FLAG", (x, y),
                    hide_ref=True, hide_value=True)
        pin_label(flg, "1", net, "left")

    # ---- 图面说明 ----
    add_text("C3 SuperMini 正面插入（元件面朝上）、USB-C 嵌板底缺口：J1 左排 6=3V3/7=GND/8=5V，J2 右排 6=SDA/7=SCL", 20.32, 20.32)
    add_text("装板前以 SuperMini 实物丝印核对方向；IO6=SCL、IO7=SDA 与固件一致", 20.32, 24.13)
    add_text("OLED J3：GND/3V3/SCL/SDA；J4/J6 两个传感器口并联（VCC/GND/SCL/SDA），MPU 与 QMC 各插一组", 20.32, 104.14)
    add_text("全直插：J5 -> D1(1N5819) 防倒灌 -> +5V_SYS；C1 100uF；C3 10uF 去耦。无 GPIO 扩展排针", 20.32, 207.01)
    add_text("I2C 上拉由 OLED/传感器模块自带；载板只做滤波与保护，避免并联过强", 127.0, 207.01)


# ---------------------------------------------------------------- 输出

def emit_property(name, value, x, y, rot=0, hide=False, justify=None, size=1.27):
    eff = f"(effects (font (size {f(size)} {f(size)}))"
    if justify:
        eff += f" (justify {justify})"
    if hide:
        eff += " (hide yes)"
    eff += ")"
    return (f'    (property "{name}" "{value}"\n'
            f"      (at {f(x)} {f(y)} {rot})\n"
            f"      {eff}\n"
            f"    )")


def emit_symbol(inst):
    x, y = inst["at"]
    lines = [
        "  (symbol",
        f'    (lib_id "{inst["lib"]}")',
        f"    (at {f(x)} {f(y)} {inst['rot']})",
        "    (unit 1)",
        "    (exclude_from_sim no)",
        "    (in_bom yes)",
        "    (on_board yes)",
        "    (dnp no)",
        f'    (uuid "{uid(inst["ref"])}")',
    ]
    overrides = inst["props"]
    if "Reference" in overrides:
        dx, dy, just = overrides["Reference"]
        rpos = (x + dx, y + dy)
    else:
        pdx, pdy = lib_prop_off(inst["lib"], "Reference")
        rx, ry = rot_off(pdx, pdy, inst["rot"])
        rpos = (x + rx, y + ry)
    pa = 90 if inst["rot"] % 180 else 0
    lines.append(emit_property("Reference", inst["ref"], rpos[0], rpos[1], rot=pa,
                               hide=inst["hide_ref"],
                               justify=overrides.get("Reference", (0, 0, None))[2]))
    if "Value" in overrides:
        dx, dy, just = overrides["Value"]
        vpos = (x + dx, y + dy)
    else:
        pdx, pdy = lib_prop_off(inst["lib"], "Value")
        vx, vy = rot_off(pdx, pdy, inst["rot"])
        vpos = (x + vx, y + vy)
    lines.append(emit_property("Value", inst["value"], vpos[0], vpos[1], rot=pa,
                               hide=inst["hide_value"],
                               justify=overrides.get("Value", (0, 0, None))[2]))
    lines.append(emit_property("Footprint", inst["fp"], x, y, rot=pa, hide=True))
    ds = "" if inst["lib"].startswith("power:") else "~"
    lines.append(emit_property("Datasheet", ds, x, y, rot=pa, hide=True))
    lines.append(emit_property("Description", lib_desc(inst["lib"]), x, y, rot=pa, hide=True))
    for num in sorted(inst["pins"], key=int):
        lines.append(f'    (pin "{num}"\n      (uuid "{uid(inst["ref"] + "-pin" + num)}")\n    )')
    lines += [
        "    (instances",
        f'      (project "{PROJECT}"',
        f'        (path "/{ROOT_UUID}"',
        f'          (reference "{inst["ref"]}")',
        "          (unit 1)",
        "        )",
        "      )",
        "    )",
        "  )",
    ]
    return "\n".join(lines)


def emit_all():
    out = ["(kicad_sch", "\t(version 20250114)", '\t(generator "eeschema")',
           '\t(generator_version "9.0")', f'\t(uuid "{ROOT_UUID}")',
           f'\t(paper "{PAPER}")', "\t(title_block",
           f'\t\t(title "{TITLE}")', f'\t\t(date "{DATE}")',
           f'\t\t(rev "{REV}")',
           '\t\t(comment 1 "C3 SuperMini + SSD1306 + MPU6050/QMC5883P")',
           '\t\t(comment 2 "I2C: SCL=GPIO6, SDA=GPIO7；烧录/日志走 SuperMini 的 USB-C")',
           "\t)", "\t(lib_symbols"]
    for lib_id in (
        "Connector_Generic:Conn_01x02",
        "Connector_Generic:Conn_01x04",
        "Connector_Generic:Conn_01x08",
        "Device:C",
        "Device:C_Polarized",
        "Device:D_Schottky",
        "power:PWR_FLAG",
    ):
        out.append(lib_symbol_text(lib_id))
    out.append("\t)")
    for x, y, tag in JUNCTIONS:
        out.append(f'  (junction\n    (at {f(x)} {f(y)})\n    (diameter 0)\n'
                   f"    (color 0 0 0 0)\n    (uuid \"{uid('junc-' + tag)}\")\n  )")
    for x, y, tag in NCS:
        out.append(f'  (no_connect\n    (at {f(x)} {f(y)})\n    (uuid "{uid("nc-" + tag)}")\n  )')
    for x1, y1, x2, y2, tag in WIRES:
        out.append(f"  (wire\n    (pts\n      (xy {f(x1)} {f(y1)}) (xy {f(x2)} {f(y2)})\n    )\n"
                   f"    (stroke (width 0) (type default))\n    (uuid \"{uid('wire-' + tag)}\")\n  )")
    for name, x, y, justify in LABELS:
        out.append(f'  (label "{name}"\n    (at {f(x)} {f(y)} 0)\n'
                   f"    (effects (font (size 1.27 1.27)) (justify {justify} bottom))\n"
                   f"    (uuid \"{uid(f'label-{name}-{f(x)}-{f(y)}')}\")\n  )")
    for text, x, y in TEXTS:
        out.append(f'  (text "{text}"\n    (exclude_from_sim no)\n    (at {f(x)} {f(y)} 0)\n'
                   f"    (effects (font (size 1.27 1.27)) (justify left bottom))\n"
                   f"    (uuid \"{uid(f'text-{f(x)}-{f(y)}')}\")\n  )")
    for inst in sorted(SYMBOLS, key=lambda s: (s["ref"][0] != "#", s["ref"])):
        out.append(emit_symbol(inst))
    out += ["\t(sheet_instances\n\t\t(path \"/\"\n\t\t\t(page \"1\")\n\t\t)\n\t)",
            "\t(embedded_fonts no)", ")"]
    return "\n".join(out) + "\n"


def write_project(out_path):
    pro_path = os.path.join(os.path.dirname(out_path), PROJECT + ".kicad_pro")
    with open(pro_path, "w", encoding="utf-8", newline="\n") as fh:
        fh.write('{\n'
                 '  "board": {"design_settings": {"rule_severities": '
                 '{"lib_footprint_mismatch": "ignore"}}},\n'
                 '  "boards": [],\n'
                 '  "cvpcb": {},\n'
                 '  "erc": {},\n'
                 '  "libraries": {},\n'
                 f'  "meta": {{"filename": "{PROJECT}.kicad_pro", "version": 3}},\n'
                 '  "net_settings": {},\n'
                 '  "pcbnew": {},\n'
                 '  "schematic": {},\n'
                 '  "sheets": [],\n'
                 '  "text_variables": {}\n'
                 '}\n')
    return pro_path


def main():
    out_path = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT_OUT
    build()
    text = emit_all()
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with open(out_path, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(text)
    pro = write_project(out_path)
    parts = [s for s in SYMBOLS if not s["ref"].startswith("#")]
    print(f"已生成 {out_path}")
    print(f"       + {pro}")
    print(f"元件 {len(parts)} 个 / 导线 {len(WIRES)} 根 / 标签 {len(LABELS)} 个 / "
          f"空脚 {len(NCS)} 个")


if __name__ == "__main__":
    main()
