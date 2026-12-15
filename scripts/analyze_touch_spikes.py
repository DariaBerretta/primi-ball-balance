#!/usr/bin/env python3
"""Plot spike tracks, binned spike counts, and vertical motion.

Find trial folders recursively under data/experiment_021226. Rank the touch
taxels by total spike count and select up to five active taxels per receptor.
Ties are ordered by taxel ID. The motion figure overlays filtered vertical
linear acceleration with raw BMA400 X, Y, and Z.

Vertical velocity and position are estimated from filtered acceleration. A
constant acceleration correction enforces zero velocity at both recording
ends. Vertical position is measured relative to the first IMU sample.

Sample covariance pairs spike counts with mean vertical acceleration, velocity,
or position in matching time bins. It is calculated per selected taxel and
grouped by hand region. Each trial is analyzed independently.

Time zero is the first touch receiver timestamp. By default, each spike batch
is anchored to its receiver timestamp while retaining individual event offsets
from the producer's batch timestamp when available.
"""

import argparse
import csv
from pathlib import Path
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator
import numpy as np


RECEPTORS = ("Fast adapting (RA-I)", "Slow adapting (SA-II)")
STREAMS = ("touch", "touch_spikes")
TOUCH_COLOR = "#0072B2"
SPIKE_COLOR = "#C44E15"
HAND_AREAS = (
    ("Index", range(0, 12)),
    ("Middle", range(12, 24)),
    ("Ring", range(24, 36)),
    ("Little", range(36, 48)),
    ("Thumb", range(48, 60)),
    ("Palm", range(96, 144)),
)
PALM_NONPRESSURE_IDS = {107, 119, 131, 139}
RECEPTOR_LABELS = ("RA-I", "SA-II")
TIME_LABEL = "Time since first touch receiver timestamp (s)"
MOTION_QUANTITIES = (
    ("signed vertical acceleration", "m/s²"),
    ("signed vertical velocity", "m/s"),
    ("vertical position relative to start", "m"),
)
CSV_HEADER = ("trial", "hand_region", "receptor", "taxel_id", "rank", "logged_spike_count",
              "paired_bins", "covariance_spike_count_vertical_accel",
              "velocity_paired_bins", "covariance_spike_count_vertical_velocity",
              "position_paired_bins", "covariance_spike_count_vertical_position")


def discover_sessions(root):
    if not root.is_dir():
        raise ValueError(f"Experiment root does not exist: {root}")
    sessions = sorted({path.parent for path in root.rglob("*")
                       if path.name in STREAMS and path.is_dir()})
    if not sessions:
        raise ValueError(f"No touch recording folders under {root}")
    return sessions


def load_touch(path):
    """Read the receiver time and all ordered taxel channels from the touch log."""
    translate = str.maketrans("()", "  ")
    timestamps, readings = [], []
    with path.open() as stream:
        for line_num, line in enumerate(stream, 1):
            fields = line.partition("#")[0].rstrip().rstrip("\\").translate(translate).split()
            if not fields:
                continue
            if len(fields) < 4 or (readings and len(fields) - 3 != len(readings[0])):
                raise ValueError(f"{path}, line {line_num}: inconsistent touch channel count")
            try:
                timestamps.append(float(fields[2]))
                readings.append(np.asarray(fields[3:], dtype=float))
            except ValueError as exc:
                raise ValueError(f"{path}, line {line_num}: {exc}") from exc
    time, values = np.asarray(timestamps), np.asarray(readings)
    if not len(time) or not np.isfinite(time).all() or np.any(np.diff(time) < 0):
        raise ValueError(f"{path} requires finite, time-ordered touch receiver timestamps")
    return time, values


def load_spikes(path, n_taxels, origin, shared_clock):
    """Keep individual event times relative to the touch receiver origin."""
    translate = str.maketrans("()", "  ")
    batches = []
    with path.open() as stream:
        for line_num, line in enumerate(stream, 1):
            fields = line.partition("#")[0].rstrip().rstrip("\\").translate(translate).split()
            if not fields:
                continue
            try:
                seq, frame, rx = map(float, fields[:3])
                kind, ids, event_t = np.asarray(fields[3:], dtype=float).reshape(-1, 3).T
                if not np.isfinite(rx) or not np.isfinite(event_t).all():
                    raise ValueError("invalid timestamps")
                if not ((kind == 0) | (kind == 1)).all():
                    raise ValueError("expected receptor 0 (RA-I) or 1 (SA-II)")
                if not ((ids >= 0) & (ids < n_taxels) & (ids == np.floor(ids))).all():
                    raise ValueError(f"taxel ID outside integer range 0..{n_taxels - 1}")
            except ValueError as exc:
                raise ValueError(f"{path}, line {line_num}: {exc}") from exc
            if shared_clock:
                time = event_t - origin
            elif seq >= 0 and np.isfinite(frame) and frame > 0:
                # The closing readout and event time share the producer's clock.
                time = (rx - origin) + (event_t - frame)
            else:
                time = np.full(len(event_t), rx - origin)
            if len(time):
                batches.append(np.column_stack((kind, ids, time)))
    return np.concatenate(batches) if batches else np.empty((0, 3))


def select_taxels(events, n_taxels):
    event_kind, event_taxel = events[:, :2].astype(int).T
    totals = np.zeros((len(RECEPTORS), n_taxels), dtype=np.int64)
    np.add.at(totals, (event_kind, event_taxel), 1)
    ranked = np.argsort(-totals, axis=1, kind="stable")[:, :5]
    selected = []
    for kind, ids in enumerate(ranked):
        taxels = []
        for taxel in ids[totals[kind, ids] > 0]:
            track = events[(event_kind == kind) & (event_taxel == taxel), 2]
            taxels.append((int(taxel), int(totals[kind, taxel]), track))
        selected.append(taxels)
    return selected


def plot_tracks(path, label, time, readings, selected):
    n_rows = max(1, *(len(taxels) for taxels in selected))
    fig, axes = plt.subplots(n_rows, len(RECEPTORS), sharex=True, squeeze=False,
                             figsize=(14, 2.0 * n_rows + 1.5), layout="constrained")
    fig.suptitle(label, x=0.02, ha="left")
    fig.supxlabel(TIME_LABEL)
    fig.supylabel("Touch reading (recorded units)")
    fig.legend(handles=[
        Line2D([], [], color=TOUCH_COLOR, label="Touch reading"),
        Line2D([], [], marker="|", linestyle="none", markersize=11,
               color=SPIKE_COLOR, label="Spike time"),
    ], loc="outside upper right", ncols=2, frameon=False)
    first, last = time[0], time[-1]
    for kind, (name, taxels) in enumerate(zip(RECEPTORS, selected)):
        if not taxels:
            ax = axes[0, kind]
            ax.set_title(name)
            ax.text(0.5, 0.5, "No spikes", transform=ax.transAxes, ha="center")
        for ax in axes[max(1, len(taxels)):, kind]:
            ax.set_axis_off()
        axes[max(1, len(taxels)) - 1, kind].tick_params(labelbottom=True)
        for row, (taxel, count, track) in enumerate(taxels):
            ax = axes[row, kind]
            title = f"Taxel {taxel} · {count} {'spike' if count == 1 else 'spikes'}"
            ax.set_title(f"{name}\n{title}" if row == 0 else title, fontsize=10)
            ax.plot(time, readings[:, taxel], color=TOUCH_COLOR, linewidth=1.0,
                    marker="." if len(time) == 1 else None)
            ax.margins(y=0.16)
            ax.vlines(track, 0.025, 0.105, transform=ax.get_xaxis_transform(),
                      color=SPIKE_COLOR, linewidth=0.8, alpha=0.8)
            first, last = min(first, track.min()), max(last, track.max())
            ax.yaxis.set_major_locator(MaxNLocator(nbins=3))
            ax.grid(axis="x", alpha=0.18)
    margin = 0.015 * (last - first) if last > first else 0.05
    axes[0, 0].set_xlim(first - margin, last + margin)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def load_acceleration(path, origin, filtered):
    delimiters = str.maketrans("()", "  ")
    with path.open() as stream:
        rows = (line.rstrip().rstrip("\\").translate(delimiters) for line in stream)
        log = np.loadtxt(rows, ndmin=2)
    fields = 10 if filtered else 8
    if log.shape[1] != fields or not len(log):
        raise ValueError(f"{path} requires samples with {fields} fields each")
    # Three dumper fields precede the payload. The sixth filtered payload
    # field is gravity-subtracted vertical linear acceleration.
    time = log[:, 2] - origin
    values = log[:, 8] if filtered else log[:, 4:7]
    if (not np.isfinite(time).all() or not np.isfinite(values).all()
            or np.any(np.diff(time) < 0)):
        raise ValueError(f"{path} requires finite acceleration and time-ordered receiver timestamps")
    return time, values


def covered_bins(time, edges):
    """Require full coverage, including through gaps in either stream."""
    if len(time) < 2:
        return np.zeros(len(edges) - 1, dtype=bool)
    dt = np.diff(time)
    gaps = dt > 5 * np.median(dt)
    changes = np.zeros(len(edges), dtype=int)
    starts = np.searchsorted(edges[1:], time[:-1][gaps], side="right")
    stops = np.searchsorted(edges[:-1], time[1:][gaps], side="left")
    np.add.at(changes, starts, 1)
    np.add.at(changes, stops, -1)
    return ((edges[:-1] >= time[0]) & (edges[1:] <= time[-1])
            & (changes.cumsum()[:-1] == 0))


def average_simultaneous_samples(time, values):
    time, first, repeats = np.unique(time, return_index=True, return_counts=True)
    return time, np.add.reduceat(values, first) / repeats


def bin_vertical(time, values, edges):
    """Average the piecewise-linear signal over each fully covered bin."""
    time, values = average_simultaneous_samples(time, values)
    binned = np.full(len(edges) - 1, np.nan)
    valid = covered_bins(time, edges)
    if not valid.any():
        return binned
    dt = np.diff(time)
    area = np.r_[0, np.cumsum((values[1:] + values[:-1]) * dt / 2)]
    bin_edges = np.stack((edges[:-1][valid], edges[1:][valid]))
    indices = (np.searchsorted(time, bin_edges, side="right") - 1).clip(0, len(dt) - 1)
    elapsed = bin_edges - time[indices]
    slopes = np.diff(values) / dt
    integral = area[indices] + values[indices] * elapsed + slopes[indices] * elapsed**2 / 2
    binned[valid] = (integral[1] - integral[0]) / (bin_edges[1] - bin_edges[0])
    return binned


def integrate_vertical(time, acceleration):
    """Integrate piecewise-linear acceleration with stationary endpoints."""
    time, acceleration = average_simultaneous_samples(time, acceleration)
    if len(time) < 2:
        raise ValueError("Need at least two distinct IMU timestamps")
    if not covered_bins(time, time[[0, -1]])[0]:
        raise ValueError("A gap in the filtered IMU recording prevents integration")

    dt = np.diff(time)
    mean_acceleration = (acceleration[:-1] + acceleration[1:]) / 2
    correction = (mean_acceleration @ dt) / (time[-1] - time[0])
    velocity = np.r_[0.0, np.cumsum((mean_acceleration - correction) * dt)]
    velocity[-1] = 0.0
    corrected = acceleration - correction
    # Integrate velocity exactly within each interval of linear acceleration.
    displacement = velocity[:-1] * dt + (2 * corrected[:-1] + corrected[1:]) * dt**2 / 6
    position = np.r_[0.0, np.cumsum(displacement)]
    return time, velocity, position


def hand_area(taxel):
    if taxel not in PALM_NONPRESSURE_IDS:
        for name, ids in HAND_AREAS:
            if taxel in ids:
                return name
    return "Unmapped"


def plot_motion(path, label, edges, touch_valid, selected, filtered, raw):
    fig = plt.figure(figsize=(14, 19), layout="constrained")
    grid = fig.add_gridspec(5 + len(MOTION_QUANTITIES), 1)
    fig.suptitle(label)
    top = fig.add_subplot(grid[0])
    time_axes = [top, *(fig.add_subplot(grid[i], sharex=top) for i in range(1, 5))]
    motion = None
    motion_error = "Filtered vertical acceleration unavailable"
    if filtered is not None:
        try:
            motion = integrate_vertical(*filtered)
        except ValueError as error:
            motion_error = str(error)
    velocity_signal, position_signal = (None, None)
    if motion is not None:
        time, velocity, position = motion
        velocity_signal, position_signal = (time, velocity), (time, position)
    pairings = []
    for signal in (filtered, velocity_signal, position_signal):
        if signal is None:
            pairings.append((np.zeros_like(touch_valid), np.empty(0)))
            continue
        binned = bin_vertical(*signal, edges)
        paired = touch_valid & np.isfinite(binned)
        values = binned[paired]
        pairings.append((paired, values - values.mean() if values.size else values))

    bin_ms = (edges[1] - edges[0]) * 1000
    has_complete_bins = touch_valid.any()
    results = []
    for kind, (ax, name, taxels) in enumerate(zip(time_axes[:2], RECEPTORS, selected)):
        ax.set_title(f"{name} · spike counts in {bin_ms:g} ms bins")
        ax.set_ylabel("Spikes per bin")
        ax.yaxis.set_major_locator(MaxNLocator(integer=True))
        for rank, (taxel, total, track) in enumerate(taxels, 1):
            counts = np.histogram(track, bins=edges)[0]
            if has_complete_bins:
                ax.stairs(np.where(touch_valid, counts, np.nan), edges, baseline=None,
                          label=f"Taxel {taxel}")
            covariances = []
            for paired, centered_motion in pairings:
                n = len(centered_motion)
                covariance = np.nan
                if n >= 2:
                    paired_counts = counts[paired]
                    covariance = (paired_counts - paired_counts.mean()) @ centered_motion / (n - 1)
                covariances.append((n, covariance))
            results.append((hand_area(taxel), kind, taxel, rank, total, covariances))
        ax.set_ylim(0, max(1, ax.get_ylim()[1]))
        if taxels and has_complete_bins:
            ax.legend(loc="upper right", ncols=5, fontsize=8)
        else:
            body = "No complete touch bins" if taxels else "No spikes"
            ax.text(0.5, 0.5, body, ha="center", va="center", transform=ax.transAxes)

    ax = time_axes[2]
    ax.set_title("Filtered vertical acceleration and raw BMA400 axes")
    if raw is not None:
        time, xyz = raw
        for name, values, color in zip(("X", "Y", "Z"), xyz.T,
                                       ("#4477AA", "#228833", "#CC6677")):
            ax.plot(time, values, color=color, alpha=0.8, linewidth=1, label=f"Raw {name}")
    if filtered is not None:
        time, values = filtered
        ax.plot(time, values, color="#171717", linewidth=1.5, zorder=4, label="Filtered vertical linear")
    if ax.lines:
        ax.legend(loc="upper right", ncols=4, fontsize=8)
    else:
        ax.text(0.5, 0.5, "Acceleration unavailable", ha="center", va="center", transform=ax.transAxes)
    ax.set_ylabel("Acceleration (m/s²)")
    plot_vertical_motion(time_axes[3], time_axes[4], motion, motion_error)
    time_axes[-1].set_xlabel(TIME_LABEL)
    for ax in time_axes[:-1]:
        ax.tick_params(labelbottom=False)
    for ax in time_axes:
        ax.grid(alpha=0.2)

    for index, (quantity, units) in enumerate(MOTION_QUANTITIES):
        ax = fig.add_subplot(grid[5 + index])
        plot_covariance(ax, results, index, quantity, units)
    fig.savefig(path, dpi=150)
    plt.close(fig)
    return results


def plot_vertical_motion(velocity_axis, position_axis, motion, unavailable_message):
    velocity_axis.set_title("Estimated vertical velocity")
    velocity_axis.set_ylabel("Velocity (m/s)")
    position_axis.set_title("Estimated vertical position relative to start")
    position_axis.set_ylabel("Position (m)")

    if motion is None:
        for ax in (velocity_axis, position_axis):
            ax.text(0.5, 0.5, unavailable_message, ha="center", va="center", transform=ax.transAxes)
        return

    time, velocity, position = motion
    velocity_axis.plot(time, velocity, color=TOUCH_COLOR, linewidth=1.3)
    position_axis.plot(time, position, color=TOUCH_COLOR, linewidth=1.3)


def plot_covariance(ax, results, index, quantity, units):
    areas = {name: index for index, (name, _) in enumerate(HAND_AREAS)}
    ordered = sorted({(area, taxel) for area, _, taxel, *_ in results},
                     key=lambda item: (areas.get(item[0], len(areas)), item[1]))
    positions = {key: i for i, key in enumerate(ordered)}
    ax.set_title(f"Spike-count covariance with {quantity}")
    ax.set_ylabel(f"Covariance\n[(spikes/bin) × ({units})]")
    ax.axhline(0, color="0.5", linewidth=0.8)
    for kind, (name, color, marker, offset) in enumerate(zip(
        RECEPTOR_LABELS, (TOUCH_COLOR, SPIKE_COLOR), ("o", "D"), (-0.14, 0.14)
    )):
        rows = [(positions[area, taxel] + offset, values[index][1])
                for area, receptor, taxel, _, _, values in results
                if receptor == kind and np.isfinite(values[index][1])]
        if rows:
            ax.scatter(*zip(*rows), color=color, marker=marker, s=28, label=name, zorder=3)
    if ordered:
        ax.set_xlim(-0.5, len(ordered) - 0.5)
    ax.set_xticks(range(len(ordered)), [f"{area}\nTaxel {taxel}" for area, taxel in ordered])
    for position in range(1, len(ordered)):
        if ordered[position][0] != ordered[position - 1][0]:
            ax.axvline(position - 0.5, color="0.8", linewidth=0.7)
    ax.grid(axis="y", alpha=0.2)
    if ax.collections:
        ax.legend(loc="upper right", fontsize=8)
    else:
        body = "Fewer than two paired bins" if results else "No active taxels"
        ax.text(0.5, 0.75, body, ha="center", va="center", transform=ax.transAxes)


def analyze_trial(session, folder, label, width, shared_clock):
    time, readings = load_touch(session / "touch" / "data.log")
    origin = time[0]
    time = time - origin
    events = load_spikes(session / "touch_spikes" / "data.log", readings.shape[1], origin, shared_clock)
    selected = select_taxels(events, readings.shape[1])
    folder.mkdir(parents=True, exist_ok=True)
    plot_tracks(folder / "spike_tracks_and_touch.png", label, time, readings, selected)

    accelerometers, errors = {}, []
    for stream in ("bma400_filtered", "bma400"):
        try:
            accelerometers[stream] = load_acceleration(session / stream / "data.log", origin,
                                                       stream == "bma400_filtered")
        except (OSError, ValueError) as error:
            errors.append(str(error))
    n_bins = max(1, int(np.ceil(time[-1] / width)))
    edges = np.arange(n_bins + 1) * width
    touch_valid = covered_bins(np.unique(time), edges)
    results = plot_motion(folder / "spike_counts_and_motion.png", label, edges, touch_valid,
                          selected, accelerometers.get("bma400_filtered"), accelerometers.get("bma400"))
    return results, errors


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("experiment", nargs="?", type=Path, default=Path("data/experiment_021226"))
    parser.add_argument("--out", type=Path, help="Output directory (default: ROOT/spike_motion_analysis)")
    parser.add_argument("--bin-ms", type=float, default=20, help="Spike bin width in ms (default: 20)")
    parser.add_argument("--shared-clock", action="store_true",
                        help="Use original per-spike times when recorder and producer clocks are synced")
    args = parser.parse_args()
    width = args.bin_ms / 1000
    if not np.isfinite(width) or width <= 0:
        parser.error("--bin-ms must give a positive finite bin width")
    out = args.out if args.out is not None else args.experiment / "spike_motion_analysis"
    had_errors = False
    saved = 0
    try:
        sessions = discover_sessions(args.experiment)
        out.mkdir(parents=True, exist_ok=True)
        with (out / "taxel_motion_covariance.csv").open("w", newline="", encoding="utf-8") as file:
            writer = csv.writer(file)
            writer.writerow(CSV_HEADER)
            for session in sessions:
                relative = session.relative_to(args.experiment)
                label = relative.as_posix() if relative.parts else args.experiment.name
                try:
                    rows, errors = analyze_trial(session, out / relative, label, width,
                                                 args.shared_clock)
                    saved += 1
                except (OSError, ValueError) as error:
                    rows, errors = (), (str(error),)
                for area, kind, taxel, rank, total, covariances in rows:
                    statistics = [item for n, value in covariances
                                  for item in (n, value if np.isfinite(value) else "")]
                    writer.writerow((label, area, RECEPTOR_LABELS[kind], taxel, rank, total,
                                     *statistics))
                for error in errors:
                    print(f"{label}: {error}", file=sys.stderr)
                had_errors |= bool(errors)
    except (OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")
    print(f"Saved figures for {saved} of {len(sessions)} trials in {out}")
    return int(had_errors)


if __name__ == "__main__":
    raise SystemExit(main())
