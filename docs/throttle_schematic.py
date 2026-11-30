"""Draws throttle_schematic.png.  Needs: pip install schemdraw"""
import schemdraw
import schemdraw.elements as elm

schemdraw.config(fontsize=11, unit=2.2)
with schemdraw.Drawing(file="throttle_schematic.png", dpi=150, show=False) as d:
    # ESP32 DAC -> + input (top input after flip)
    d += elm.Dot(open=True).label("ESP32 GPIO25\nDAC 0-3.3 V", loc="left")
    d += elm.Line().right(1.2)
    d += (nin := elm.Dot())
    d += elm.Resistor().down().label("R1 10 kΩ\npull-down", loc="top")
    d += elm.Ground()
    d += elm.Line().at(nin.center).right(1.4)
    d += (op := elm.Opamp(leads=True).flip().anchor("in2"))
    d += elm.Label().at((op.center[0] - 0.25, op.center[1] + 1.7)).label(
        "U1 MCP6002 (half A)\npin 8 = +5 V, pin 4 = GND\n(power + decoupling below)", fontsize=9.5)
    # feedback below: - input -> node; node -> R3 -> GND; node -> R2 -> output
    d += elm.Line().at(op.in1).left(0.6)
    d += elm.Line().down(1.6)
    d += (nfb := elm.Dot())
    d += elm.Resistor().down().label("R3 (Rg) 20 kΩ", loc="bottom")
    d += elm.Ground()
    d += elm.Resistor().at(nfb.center).right().tox(op.out).label("R2 (Rf) 10 kΩ", loc="bottom")
    d += elm.Line().up().toy(op.out)
    d += elm.Dot().at(op.out)
    # output -> 1 k -> SIGNAL
    d += elm.Line().at(op.out).right(0.4)
    d += elm.Resistor().right().label("R4 1 kΩ", loc="top")
    d += (sig := elm.Dot())
    d += elm.Line().right(2.6)
    d += (nb := elm.Dot())
    d += elm.Line().right(1.4)
    d += elm.Dot(open=True).label("SIGNAL\n(old pot wiper)\nspeed controller", loc="right")
    d += elm.Switch().at(nb.center).down().label("brake sensor\n(closes on lever)", loc="bottom", fontsize=10)
    d += elm.Ground()
    # divider to GPIO34
    d += elm.Line().at(sig.center).down(1.5)
    d += elm.Resistor().down().label("R5 10 kΩ", loc="bottom")
    d += (nd := elm.Dot())
    d += elm.Resistor().down().label("R6 20 kΩ", loc="bottom")
    d += elm.Ground()
    d += elm.Line().at(nd.center).right(2.6)
    d += (nc3 := elm.Dot())
    d += elm.Capacitor().down().label("C3 100 nF\nceramic\n(optional filter)", loc="bottom", fontsize=10)
    d += elm.Ground()
    d += elm.Line().at(nc3.center).right(2.0)
    d += elm.Dot(open=True).label("ESP32 GPIO34\nADC brake sense", loc="right")
    # power input + decoupling
    yp = -7.6
    d += elm.Dot(open=True).at((-1.0, yp)).label("+5 V in\n(controller\npot wire)", loc="left")
    d += elm.Line().right(2.0)
    d += (n2 := elm.Dot())
    d += elm.Capacitor(polar=True).down().label("C2 10 µF\n16 V+, stripe\n(−) to GND", loc="bottom", fontsize=10)
    d += elm.Ground()
    d += elm.Line().at(n2.center).right(3.2)
    d += (n1 := elm.Dot())
    d += elm.Capacitor().down().label("C1 100 nF\nceramic, at\nU1 pins 8-4", loc="bottom", fontsize=10)
    d += elm.Ground()
    d += elm.Line().at(n1.center).right(2.4)
    d += elm.Dot(open=True).label("U1 pin 8 (Vdd)", loc="right")
    d += elm.Label().at((-2.6, yp - 3.6)).label(
        "C2 at the board's 5 V input; C1 as close to U1 pins 8 and 4 as possible. "
        "U1 unused half B: pin 5 to GND, pin 6 to pin 7.", loc="right", fontsize=10)
    # notes
    d += elm.Label().at((-2.6, 3.4)).label(
        "Throttle interface: gain = 1 + R2/R3 = 1.5, so 0-3.3 V from the DAC becomes 0-4.95 V", loc="right", fontsize=12)
    d += elm.Label().at((-2.6, 2.8)).label(
        "All grounds common: ESP32 GND = controller GND = U1 pin 4. Pot removed; its +5 V wire powers U1.",
        loc="right", fontsize=10)
