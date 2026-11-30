"""INA260 bench test schematic. Needs: pip install schemdraw"""
import schemdraw
import schemdraw.elements as elm

schemdraw.config(fontsize=11, unit=2.2)
with schemdraw.Drawing(file="ina260_bench.png", dpi=150, show=False) as d:
    ic = elm.Ic(pins=[
        elm.IcPin(name="VIN+", side="left", slot="2/2"),
        elm.IcPin(name="VIN−", side="left", slot="1/2"),
        elm.IcPin(name="SDA", side="right", slot="4/4"),
        elm.IcPin(name="SCL", side="right", slot="3/4"),
        elm.IcPin(name="VCC", side="right", slot="2/4"),
        elm.IcPin(name="GND", side="right", slot="1/4"),
    ], size=(4.4, 5.0), edgepadW=0.6, leadlen=0.8,
       label="INA260\nAdafruit 4226\n\n2 mΩ shunt\nbetween VIN+\nand VIN−", lblsize=10)
    d += ic
    # logic side
    d += elm.Line().at(ic.SDA).right(2.6)
    d += elm.Dot(open=True).label("ESP32 GPIO 21 (SDA)", loc="right")
    d += elm.Line().at(ic.SCL).right(2.6)
    d += elm.Dot(open=True).label("ESP32 GPIO 22 (SCL)", loc="right")
    d += elm.Line().at(ic.VCC).right(2.6)
    d += elm.Dot(open=True).label("ESP32 3V3", loc="right")
    d += elm.Line().at(ic.GND).right(1.2)
    d += (g := elm.Dot())
    d += elm.Line().right(1.4)
    d += elm.Dot(open=True).label("ESP32 GND", loc="right")
    d += elm.Line().at(g.center).down(1.0)
    d += elm.Ground().label("common GND", loc="right", fontsize=10)
    # power path
    d += elm.Line().at(ic["VIN+"]).left(1.6)
    d += (top := elm.Dot())
    d += elm.Line().at(ic["VIN−"]).left(0.8)
    d += elm.Resistor().down().label("R_load 10 Ω\n(≥ ¼ W at 1 V)", loc="bottom")
    d += (bot := elm.Dot())
    d += elm.Ground().label("common GND", loc="right", fontsize=10)
    d += elm.Line().at(top.center).left(2.2)
    d += (src := elm.SourceV().down().reverse().toy(bot.center).label("Supply CH2\n1.0 V\n0.2 A limit", loc="bottom"))
    d += elm.Line().tox(bot.center)
    x0 = src.center[0] - 1.6
    d += elm.Label().at((x0, top.center[1] + 2.6)).label(
        "INA260 bench test: CH2+ → VIN+ → VIN− → R_load → CH2−   (expect ≈ 1.0 V, 0.10 A, 0.1 W)",
        loc="right", fontsize=12)
    d += elm.Label().at((x0, top.center[1] + 2.0)).label(
        "On the bike: CH2 = 24 V battery after the kill switch; R_load = speed controller + motor; use wire rated ≥ 8 A",
        loc="right", fontsize=10)
