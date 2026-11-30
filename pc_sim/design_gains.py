"""design_gains.py -- pick the PI current-loop gains from the state-space model.

Usage:  python3 design_gains.py            (needs numpy + matplotlib only)
Saves:  gain_design.png  and prints the design numbers.

Steps
  1. State-space plant: the report's bike model  m v' = F_r + k_m i - b v - m g sin(theta)
     plus a FIRST-ORDER current path: the speed controller's duty d lags the
     throttle u with time constant tau_c, and motor current follows duty almost
     instantly (L/R = 1.25 ms << 10 ms loop), i_m = (d Vb - k_e w)/R.
     States x = [v, d], input u = throttle, output y = battery current = d * i_m.
  2. Linearize around the operating point -> A, B, C, D.
  3. Fast part of u -> i_batt is first order: K / (tau_c s + 1).
     PI with pole-zero cancellation: ki/kp = 1/tau_c, kp = tau_c / (K tau_cl).
     That makes the closed loop first order with time constant tau_cl.
  4. Check every candidate on the FULL nonlinear model with the firmware's
     ramp, dead band, caps and 100 Hz sampling: rise time, overshoot, how fast
     a load step is rejected, and phase margin with the sample delay.

Every plant number is an estimate (same as sim.cpp). After the bench test,
change PLANT below and run this again.
"""
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# ---------------------------------------------------------------- plant numbers
PLANT = dict(
    R=0.4,          # ohm, winding resistance              -> multimeter
    Ke=0.0116,      # V/(rad/s) = Kt (N*m/A)               -> datasheet 11.598 mNm/A
    tau_c=0.005,    # s, MOSFET module: motor L/R (~1.3 ms) + INA260 averaging (~9 ms window), lumped
    deadband=0.0,   # MOSFET module: duty maps straight to motor voltage, no dead band
    N=5.0,          # motor : roller reduction
    rr=0.022,       # m, roller radius
    Vb=27.3,        # V, pack (measured, 7S)
)
STAND = dict(m=4.0, b=8.0)      # rear wheel on the stand (equivalent mass, trainer drag)
ROAD = dict(m=90.0, b=3.3)      # bike + rider
FIRMWARE = dict(kp=0.05, ki=1.25)  # gains designed for the old 555 controller (50 ms lag, 10% dead band)
RAMP = 2.0                      # throttle per second (soft start), as in control.h
TS = 0.01                       # 100 Hz control loop
TD = 1.5 * TS                   # effective delay: 1 sample of measurement + half a sample of hold

p = PLANT
k_m = p["Ke"] * p["N"] / p["rr"]          # N per A at the roller (force constant)
print(f"force constant k_m = Kt*N/rr = {k_m:.2f} N/A")


def batt_current(v, d):
    """Battery current for speed v and duty d (one-quadrant controller, no regen)."""
    i_m = max((d * p["Vb"] - k_m * v) / p["R"], 0.0)
    return d * i_m, i_m


def f(x, u, bike, F_load=0.0):
    """Nonlinear state derivative, x = [v, d]."""
    v, d = x
    cmd = 0.0 if u < p["deadband"] else (u - p["deadband"]) / (1 - p["deadband"])
    _, i_m = batt_current(v, d)
    v_dot = (k_m * i_m - bike["b"] * v - F_load) / bike["m"]
    d_dot = (cmd - d) / p["tau_c"]
    return np.array([v_dot, d_dot])


def operating_point(i_target, bike):
    """Steady state where battery current = i_target (bisection on duty)."""
    def i_ss(d):
        v = d * p["Vb"] * k_m / (k_m**2 + bike["b"] * p["R"])   # force balance with i_m
        return batt_current(v, d)[0], v
    lo, hi = 0.0, 1.0
    for _ in range(60):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if i_ss(mid)[0] < i_target else (lo, mid)
    d = (lo + hi) / 2
    v = i_ss(d)[1]
    u = p["deadband"] + d * (1 - p["deadband"])
    return np.array([v, d]), u


def linearize(x0, u0, bike, eps=1e-6):
    """A, B, C, D by finite differences."""
    n = len(x0)
    A = np.zeros((n, n)); B = np.zeros((n, 1)); C = np.zeros((1, n))
    for j in range(n):
        dx = np.zeros(n); dx[j] = eps
        A[:, j] = (f(x0 + dx, u0, bike) - f(x0 - dx, u0, bike)) / (2 * eps)
        C[0, j] = (batt_current(*(x0 + dx))[0] - batt_current(*(x0 - dx))[0]) / (2 * eps)
    B[:, 0] = (f(x0, u0 + eps, bike) - f(x0, u0 - eps, bike)) / (2 * eps)
    return A, B, C, np.zeros((1, 1))


def G_of(A, B, C, D, w):
    """Frequency response of the linear plant at rad/s values w."""
    I = np.eye(A.shape[0])
    return np.array([(C @ np.linalg.solve(1j * wk * I - A, B) + D)[0, 0] for wk in w])


def margins(kp, ki, A, B, C, D):
    """Phase margin (deg) and crossover (rad/s) of PI * plant * delay."""
    w = np.logspace(-1, 3.5, 4000)
    L = (kp + ki / (1j * w)) * G_of(A, B, C, D, w) * np.exp(-1j * w * TD)
    mag = np.abs(L)
    k = np.where((mag[:-1] >= 1) & (mag[1:] < 1))[0]
    if len(k) == 0:
        return np.nan, np.nan
    k = k[-1]
    pm = 180 + np.degrees(np.angle(L[k]))
    pm = (pm + 180) % 360 - 180          # wrap to (-180, 180]: negative = unstable
    return pm, w[k]


class PI:
    """Line-for-line port of CurrentLoop::update in control.cpp."""
    def __init__(self, kp, ki, i_max=8.0, v_motor_max=24.0, ramp=RAMP):
        self.kp, self.ki, self.i_max, self.vmm, self.ramp = kp, ki, i_max, v_motor_max, ramp
        self.integ = 0.0; self.u = 0.0

    def update(self, i_ref, i_meas, v_batt, dt):
        if i_ref <= 0:
            self.integ = 0.0; self.u = 0.0
            return 0.0
        target = min(i_ref, self.i_max)
        u_max = min(1.0, self.vmm / v_batt)
        du = self.ramp * dt
        err = target - i_meas
        cand = np.clip(self.integ + self.ki * err * dt, 0, u_max)
        u = np.clip(self.kp * err + cand, 0, u_max)
        u = np.clip(u, self.u - du, self.u + du)
        self.integ = np.clip(u - self.kp * err, 0, u_max)
        self.u = u
        return u


def simulate(kp, ki, bike, T=6.0, steps=((0.5, 3.0), (3.0, 6.0)), load=None, x0=None):
    """Nonlinear closed loop. Plant at 1 kHz, controller at 100 Hz."""
    dt = 0.001
    n = int(T / dt)
    x = np.zeros(2) if x0 is None else x0.copy()
    pi = PI(kp, ki)
    u = 0.0
    t = np.arange(n) * dt
    i_ref = np.zeros(n); i_b = np.zeros(n); thr = np.zeros(n); v = np.zeros(n)
    i_meas = 0.0
    for k in range(n):
        r = 0.0
        for (ts, val) in steps:
            if t[k] >= ts:
                r = val
        if k % 10 == 0:
            u = pi.update(r, i_meas, p["Vb"], TS)
            i_meas = batt_current(*x)[0]            # measured now, used next sample (1-sample delay)
        F = load(t[k]) if load else 0.0
        x = x + f(x, u, bike, F) * dt
        x[0] = max(x[0], 0.0)
        i_ref[k] = r; i_b[k] = batt_current(*x)[0]; thr[k] = u; v[k] = x[0]
    return t, i_ref, i_b, thr, v


def step_metrics(t, i_ref, i_b, t0, r0, r1):
    w = (t >= t0) & (t < t0 + 2.0)
    frac = (i_b[w] - r0) / (r1 - r0)
    tt = t[w] - t0
    rise = tt[np.argmax(frac >= 0.9)] if np.any(frac >= 0.9) else np.nan
    over = max(0.0, (frac.max() - 1) * 100)
    band = np.abs(frac - 1) > 0.05
    settle = tt[np.where(band)[0][-1]] if np.any(band) else 0.0
    return rise, over, settle


def load_recovery(kp, ki, bike, F=15.0):
    """Hold 3 A, add a 15 N load at t=2 s: time until current is back within 5 %."""
    t, r, i, _, _ = simulate(kp, ki, bike, T=5.0, steps=((0.2, 3.0),),
                             load=lambda tt: F if tt >= 2.0 else 0.0)
    w = t >= 2.0
    dev = np.abs(i[w] - 3.0) / 3.0
    peak = dev.max() * 100
    out = np.where(dev > 0.05)[0]
    rec = (t[w][out[-1]] - 2.0) if len(out) else 0.0
    return peak, rec


# ---------------------------------------------------------------- 1-2. model
print("\n=== 1-2. State-space model, linearized at 3 A on the stand ===")
x0, u0 = operating_point(3.0, STAND)
A, B, C, D = linearize(x0, u0, STAND)
np.set_printoptions(precision=3, suppress=True)
print(f"operating point: v = {x0[0]*3.6:.1f} km/h, duty = {x0[1]:.3f}, throttle = {u0:.3f}")
print("A =", A.tolist(), "\nB =", B.T.tolist(), "\nC =", C.tolist())
poles = np.linalg.eigvals(A)
print("poles (1/s):", np.round(np.sort(poles.real), 2),
      " -> time constants (s):", np.round(np.sort(-1 / poles.real), 3))
G0 = G_of(A, B, C, D, np.array([1e-4]))[0].real
Ghf = G_of(A, B, C, D, np.array([200.0]))[0]
K_fast = abs(Ghf) * abs(1 + 1j * 200 * p["tau_c"])   # gain of the fast (first-order) part
print(f"DC gain u->i_batt   = {G0:6.1f} A per unit throttle (after the wheel spins up)")
print(f"fast gain K (tau_c) = {K_fast:6.1f} A per unit throttle (before the wheel reacts)")

# ---------------------------------------------------------------- 3. PI design
print("\n=== 3. PI design: first-order current path K/(tau_c s + 1) ===")
print("pole-zero cancellation: ki/kp = 1/tau_c ; kp = tau_c/(K * tau_cl)")
candidates = []
for tau_cl in (0.15, 0.10, 0.05):
    kp = p["tau_c"] / (K_fast * tau_cl)
    ki = kp / p["tau_c"]
    candidates.append((f"cancel, tau_cl={tau_cl:.2f}s", kp, ki))
    print(f"  tau_cl = {tau_cl:.2f} s -> kp = {kp:.4f}, ki = {ki:.3f}  (predicted 10-90% rise = {2.2*tau_cl:.2f} s)")

# ---------------------------------------------------------------- 4. verify + search
print("\n=== 4. Check on the full nonlinear model (ramp, dead band, caps, 100 Hz) ===")
PM_MIN = 50.0   # 45 deg target + 5 deg because the plant numbers are still estimates


def evaluate(kp, ki):
    t, r, i, thr, v = simulate(kp, ki, STAND)
    r1, o1, _ = step_metrics(t, r, i, 0.5, 0.0, 3.0)
    r2, o2, _ = step_metrics(t, r, i, 3.0, 3.0, 6.0)
    _, rec = load_recovery(kp, ki, STAND)
    pm, _ = margins(kp, ki, A, B, C, D)
    return dict(kp=kp, ki=ki, rise=r1, over=max(o1, o2), rise2=r2, rec=rec, pm=pm, trace=(t, r, i, thr))


def meets(e):
    return e["rise"] < 0.3 and e["over"] < 15 and e["pm"] >= PM_MIN


def show(name, e):
    flag = "meets all" if meets(e) else "misses"
    print(f"{name:26s} kp={e['kp']:.4f} ki={e['ki']:.3f} | rise {e['rise']:.2f} s, overshoot {e['over']:4.1f} %, "
          f"load recovery {e['rec']:.2f} s, phase margin {e['pm']:4.1f} deg -> {flag}")


textbook = evaluate(candidates[1][1], candidates[1][2])
firmware_old = evaluate(FIRMWARE["kp"], FIRMWARE["ki"])
show("textbook (tau_cl=0.10 s)", textbook)
show("old firmware gains", firmware_old)
print("-> textbook gains are too slow from rest: the back-EMF sag (and any dead band) "
      f"(DC gain {G0:.0f} vs fast gain {K_fast:.0f} A/unit) both have to be overcome by the integral.")

REC_MAX = 0.10  # s, load-step recovery we consider "fast enough"
print(f"\nGrid search: rise < 0.3 s, overshoot < 15 %, phase margin >= {PM_MIN:.0f} deg, "
      f"load recovery <= {REC_MAX:.2f} s; among those, the LARGEST phase margin (most robust).")
KP = np.array([0.002, 0.005, 0.010, 0.015, 0.020, 0.030, 0.050, 0.080])
KI = np.array([0.10, 0.25, 0.50, 0.75, 1.00, 1.25, 2.00])
grid = [[evaluate(kp, ki) for ki in KI] for kp in KP]
ok = [e for row in grid for e in row if meets(e)]
ok = [e for e in ok if e["rec"] <= REC_MAX + 1e-9]
best = max(ok, key=lambda e: e["pm"])
show("CHOSEN", best)

# ---------------------------------------------------------------- plots
fig, ax = plt.subplots(1, 2, figsize=(12, 5.2), gridspec_kw=dict(width_ratios=[1, 1.15]))
for name, e, style in (("textbook pole-zero cancel", textbook, ":"),
                       ("old firmware (kp 0.04, ki 2.0)", firmware_old, "--"),
                       (f"chosen (kp {best['kp']:.2f}, ki {best['ki']:.2f})", best, "-")):
    t, r, i, thr = e["trace"]
    ax[0].plot(t, i, style, lw=2, label=name)
ax[0].plot(t, r, color="0.5", lw=1, label="i_ref")
ax[0].set_xlabel("time (s)"); ax[0].set_ylabel("battery current (A)")
ax[0].set_title("Step response on the stand (nonlinear model)")
ax[0].legend(fontsize=8.5)

rec = np.array([[e["rec"] for e in row] for row in grid])
pm = np.array([[e["pm"] for e in row] for row in grid])
rise = np.array([[e["rise"] for e in row] for row in grid])
im = ax[1].imshow(rec, origin="lower", aspect="auto", cmap="viridis_r",
                  extent=[KI[0] - 0.125, KI[-1] + 0.125, -0.5, len(KP) - 0.5])
ax[1].set_yticks(range(len(KP))); ax[1].set_yticklabels([f"{k:.3f}" for k in KP])
for a, kp in enumerate(KP):
    for b, ki in enumerate(KI):
        e = grid[a][b]
        mark = ("ok" if e["rec"] <= REC_MAX + 1e-9 else "rec") if meets(e) else \
            ("PM" if e["pm"] < PM_MIN else "rise" if e["rise"] >= 0.3 else "OS")
        dark = e["rec"] > 0.5 * (rec.min() + rec.max())
        ax[1].text(ki, a, mark, ha="center", va="center", fontsize=8,
                   fontweight="bold" if mark == "ok" else "normal", color="white" if dark else "black")
ax[1].plot(best["ki"], list(KP).index(best["kp"]), "o", ms=14, mfc="none", mec="red", mew=2)
ax[1].plot(FIRMWARE["ki"], list(KP).index(FIRMWARE["kp"]), "x", ms=11, color="red", mew=2)
ax[1].set_xlabel("ki (throttle per A*s)")
ax[1].text(0.0, -0.2, f"PM: phase margin < {PM_MIN:.0f} deg    rise: 10-90% rise >= 0.3 s\n"
           f"OS: overshoot >= 15%    rec: load recovery > {REC_MAX:.2f} s", transform=ax[1].transAxes, fontsize=8.5); ax[1].set_ylabel("kp (throttle per A)")
ax[1].set_title("Gain map. Cell label = target missed (PM, rise, OS, rec) or ok\nred o = chosen (largest phase margin among ok), red x = old gains", fontsize=10.5)
fig.colorbar(im, ax=ax[1], label="seconds to recover after a 15 N load step")
fig.tight_layout()
fig.savefig("gain_design.png", dpi=110)
print("saved gain_design.png")
