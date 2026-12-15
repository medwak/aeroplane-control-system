"""Flight-data plots from a finished simulation."""
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from .config import Limits, DEG, KT  # noqa: E402

LAW_COLORS = {"NORMAL": "#e8f3e8", "ALTERNATE": "#fdf0d5", "DIRECT": "#fadbd8"}


def _unwrap_deg(values):
    out, offset = [], 0.0
    for i, v in enumerate(values):
        if i:
            d = v - values[i - 1]
            if d > 180:
                offset -= 360
            elif d < -180:
                offset += 360
        out.append(v + offset)
    return out


def plot_flight(sim, path, title="Flight control system - simulated flight"):
    rows = sim.rows
    t = [r["t"] for r in rows]
    col = lambda k: [r[k] for r in rows]  # noqa: E731

    fig, axes = plt.subplots(6, 1, figsize=(13, 17), sharex=True)
    fig.suptitle(title, fontsize=14, fontweight="bold")

    # shade the control-law periods
    start, law = t[0], rows[0]["law"]
    spans = []
    for r in rows[1:] + [None]:
        if r is None or r["law"] != law:
            end = r["t"] if r else t[-1]
            spans.append((start, end, law))
            if r:
                start, law = r["t"], r["law"]
    for ax in axes:
        for a, b, lw in spans:
            ax.axvspan(a, b, color=LAW_COLORS[lw], zorder=0)
        ax.grid(alpha=0.3)

    ax = axes[0]
    ax.plot(t, col("alt_ft"), label="Altitude", color="#1f4e79")
    tgt = [r["tgt_alt_ft"] if r["tgt_alt_ft"] != "" else None for r in rows]
    ax.plot(t, [v if v is not None else float("nan") for v in tgt], "--", color="#888", label="AP target")
    ax.set_ylabel("ft")
    ax.legend(loc="upper left")

    ax = axes[1]
    ax.plot(t, col("cas_kt"), color="#1f4e79", label="CAS")
    ax.axhline(Limits.vmo / KT, color="red", ls=":", label="VMO")
    ax.set_ylabel("kt")
    ax2 = ax.twinx()
    ax2.plot(t, col("throttle"), color="#c55a11", alpha=0.7, label="Throttle")
    ax2.set_ylabel("throttle")
    ax2.set_ylim(0, 1.05)
    ax.legend(loc="upper left")
    ax2.legend(loc="upper right")

    ax = axes[2]
    ax.plot(t, col("alpha_deg"), color="#7030a0", label="Angle of attack")
    ax.axhline(Limits.alpha_prot / DEG, color="orange", ls=":", label="alpha prot")
    ax.axhline(Limits.alpha_max / DEG, color="red", ls=":", label="alpha max")
    ax.plot(t, col("theta_deg"), color="#2e75b6", alpha=0.7, label="Pitch attitude")
    ax.set_ylabel("deg")
    ax.legend(loc="upper left", ncol=4)

    ax = axes[3]
    ax.plot(t, col("phi_deg"), color="#2e75b6", label="Bank")
    for v in (67, -67):
        ax.axhline(v, color="red", ls=":")
    ax.axhline(33, color="gray", ls=":")
    ax.axhline(-33, color="gray", ls=":")
    ax.set_ylabel("deg")
    ax3 = ax.twinx()
    ax3.plot(t, _unwrap_deg(col("hdg_deg")), color="#548235", alpha=0.7, label="Heading")
    ax3.set_ylabel("heading deg")
    ax.legend(loc="upper left")
    ax3.legend(loc="upper right")

    ax = axes[4]
    ax.plot(t, col("nz"), color="#1f4e79", label="Load factor")
    ax.plot(t, col("nz_cmd"), "--", color="#c55a11", alpha=0.8, label="Commanded")
    ax.set_ylabel("g")
    ax.legend(loc="upper left")

    ax = axes[5]
    ax.plot(t, col("elevator_deg"), label="Elevator")
    ax.plot(t, col("aileron_deg"), label="Aileron")
    ax.plot(t, [v * 10 for v in col("stick_pitch")], ":", label="Stick pitch x10")
    ax.plot(t, [v * 10 for v in col("stick_roll")], ":", label="Stick roll x10")
    ax.set_ylabel("deg")
    ax.set_xlabel("time (s)  -  background: green NORMAL, amber ALTERNATE, red DIRECT law")
    ax.legend(loc="upper left", ncol=4)

    for tt, lvl, msg in sim.fcc.fws.log:
        if lvl == "EVENT":
            for a in axes:
                a.axvline(tt, color="black", alpha=0.15, lw=0.8)
            axes[0].annotate(msg[:38], (tt, 1.0), xycoords=("data", "axes fraction"),
                             rotation=90, fontsize=6.5, va="top", ha="right", alpha=0.8)

    fig.tight_layout(rect=(0, 0, 1, 0.98))
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return path
