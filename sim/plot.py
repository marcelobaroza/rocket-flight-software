"""Plot simulated altitude, velocity and flight events."""

from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from sim.run import SimulationResult


def _short_label(kind: str, message: str) -> str:
    """Turn an event message into a short annotation."""
    if kind == "deploy":
        return message.split(":")[0].replace(" FIRED", " deploy")
    if "->" in message:
        return message.split("->")[1].split("(")[0].strip()
    return message


def plot_flight(result: SimulationResult, path: str | Path, show: bool = False) -> None:
    """Save a two-panel plot of altitude and velocity with event markers."""
    fig, (ax_alt, ax_vel) = plt.subplots(2, 1, sharex=True, figsize=(10, 7))
    ax_alt.plot(
        result.time_s, result.altitude_m, label="Truth altitude", color="#1f4e79"
    )
    ax_alt.plot(
        result.time_s,
        result.estimated_altitude_m,
        label="Kalman altitude",
        color="#e07a3d",
        linewidth=1.0,
        alpha=0.9,
    )
    ax_vel.plot(
        result.time_s,
        result.velocity_mps,
        label="Truth vertical velocity",
        color="#1f4e79",
    )

    peak = max(result.altitude_m)
    # Group events that happen within a short window so labels do not overlap.
    groups: list[tuple[float, list[str]]] = []
    for event in result.events.events:
        if event.kind not in ("phase", "deploy"):
            continue
        if event.kind == "deploy" and "BLOCKED" in event.message:
            continue
        label = _short_label(event.kind, event.message)
        if groups and event.time_s - groups[-1][0] < 1.0:
            if label not in groups[-1][1]:
                groups[-1][1].append(label)
            continue
        groups.append((event.time_s, [label]))

    for index, (time_s, labels) in enumerate(groups):
        for axis in (ax_alt, ax_vel):
            axis.axvline(time_s, color="#888888", linestyle="--", linewidth=0.7)
        # Alternate label height to separate neighbouring events.
        y = peak * (1.02 if index % 2 == 0 else 0.80)
        ax_alt.annotate(
            "\n".join(labels),
            xy=(time_s, y),
            xytext=(4, 0),
            textcoords="offset points",
            rotation=90,
            va="top",
            ha="left",
            fontsize=8,
            color="#333333",
        )

    ax_alt.set_ylim(
        bottom=min(-5.0, min(result.estimated_altitude_m) - 5.0), top=peak * 1.28
    )
    ax_alt.set_ylabel("Altitude (m)")
    ax_vel.set_ylabel("Velocity (m/s)")
    ax_vel.set_xlabel("Time from power-on (s)")
    ax_alt.set_title("Simulated dual-deploy flight")
    ax_alt.legend(loc="center right")
    ax_vel.legend(loc="upper right")
    ax_alt.grid(True, alpha=0.3)
    ax_vel.grid(True, alpha=0.3)
    fig.tight_layout()
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(target, dpi=140)
    if show:
        plt.show()
    plt.close(fig)
