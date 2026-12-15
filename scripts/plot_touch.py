#!/usr/bin/env python3
"""Plot iCub touch, recorded spike counts and timing, and optional BMA400 acceleration."""

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import Normalize
import numpy as np


HAND_AREAS = {
    "Thumb": slice(48, 60),
    "Index": slice(0, 12),
    "Middle": slice(12, 24),
    "Ring": slice(24, 36),
    "Little": slice(36, 48),
    "Palm": slice(96, 144),
}


def load_log(path):
    # Accept YARP Bottle parentheses and trailing backslashes in pasted logs.
    delimiters = str.maketrans("()", "  ")
    with path.open() as log:
        lines = (line.rstrip().rstrip("\\").translate(delimiters) for line in log)
        data = np.loadtxt(lines, ndmin=2)
    if not data.size:
        raise ValueError(f"No samples in {path}")
    return data


def load_spike_batches(path):
    """Summarize one variable-length Bottle at a time, keeping memory per batch small."""
    rows = []
    delimiters = str.maketrans("()", "  ")
    with path.open() as log:
        for line_number, line in enumerate(log, 1):
            fields = line.rstrip().rstrip("\\").translate(delimiters).split()
            if not fields:
                continue
            try:
                # The envelope is the closing readout time, in the event clock.
                sequence, frame, received = map(float, fields[:3])
                events = np.asarray(fields[3:], dtype=float).reshape(-1, 3)
                if not events.size or not np.isfinite(events).all() or not np.isfinite(received):
                    raise ValueError("expected receiver time and finite (receptor taxel time_s) triples")
                receptor, taxel, event_time = events.T
                if not np.all((receptor == 0) | (receptor == 1)):
                    raise ValueError("expected receptor 0 (RA-I) or 1 (SA-II)")
                if not np.all((taxel >= 0) & (taxel == np.floor(taxel))):
                    raise ValueError("expected nonnegative integer taxel IDs")
            except ValueError as error:
                raise ValueError(f"{path}, line {line_number}: {error}") from error
            if sequence < 0 or not np.isfinite(frame) or frame <= 0:
                frame = np.nan
            ra = np.count_nonzero(receptor == 0)
            oldest_ms = 1000 * (frame - event_time.min())
            rows.append((received, frame, ra, len(events) - ra, oldest_ms))
    return np.array(rows, dtype=[("rx", float), ("frame", float), ("ra", int),
                                 ("sa", int), ("oldest_ms", float)])


def plot_spikes(count_ax, timing_ax, batches, first_time, touch_time, readout_ms, shared_clock):
    rx = batches["rx"] - first_time
    # Align fixed bins to the first touch readout received by the recorder.
    bin_us = round(readout_ms * 1000)
    origin = touch_time[0]
    indices = np.rint((rx - origin) * 1e6).astype(np.int64) // bin_us
    last_touch_bin = round((touch_time.max() - origin) * 1e6) // bin_us
    # A long run of empty intervals needs only one horizontal step.
    edges = np.unique(np.r_[0, last_touch_bin + 1, indices, indices + 1])
    positions = np.searchsorted(edges, indices)
    for field, label in (("ra", "RA-I"), ("sa", "SA-II")):
        counts = np.bincount(positions, weights=batches[field], minlength=len(edges) - 1)
        count_ax.stairs(counts, origin + edges * (bin_us / 1e6), baseline=None, label=label)
    count_ax.set_title(f"Spikes received per {bin_us / 1000:g} ms readout interval")
    count_ax.set_ylabel("Spike count")
    count_ax.set_ylim(bottom=0)
    count_ax.legend(ncol=2)
    count_ax.grid(alpha=0.25)

    # Gaps between nonempty batches also include intervals with no spikes.
    if len(rx) > 1:
        timing_ax.plot(rx[1:], 1000 * np.diff(rx), ".", ms=3, color="0.45",
                       label="Between received batches")
    # This arrival offset is observable even when the skin has no sender stamp.
    # The preceding arrival is not necessarily the frame that generated the batch.
    touch_rx = np.sort(touch_time)
    overlap = rx[(rx >= touch_rx[0]) & (rx <= touch_rx[-1])]
    if overlap.size:
        previous = np.searchsorted(touch_rx, overlap, side="right") - 1
        timing_ax.plot(overlap, 1000 * (overlap - touch_rx[previous]), ".", ms=3,
                       label="Since preceding touch arrival")
    valid = np.isfinite(batches["frame"])
    if valid.any():
        timing_ax.plot(rx[valid], batches["oldest_ms"][valid], ".", ms=3,
                       label="Oldest spike to closing readout")
        if shared_clock:
            delivery_ms = 1000 * (batches["rx"][valid] - batches["frame"][valid])
            timing_ax.plot(rx[valid], delivery_ms, ".", ms=3,
                           label="Closing readout to recorder")
    else:
        note = "No spike batches received" if not rx.size else "No valid readout timestamps"
        timing_ax.text(0.02, 0.08, note, transform=timing_ax.transAxes)
    timing_ax.axhline(readout_ms, color="0.3", linestyle="--", linewidth=1,
                      label=f"Readout reference ({readout_ms:g} ms)")
    timing_ax.set_title("Spike update timing")
    timing_ax.set_ylabel("Time (ms)")
    timing_ax.legend(ncol=2)
    timing_ax.grid(alpha=0.25)


def plot_session(session, readout_ms=20.0, shared_clock=False):
    if not np.isfinite(readout_ms) or readout_ms < 0.001:
        raise ValueError("Readout period must be finite and at least 0.001 ms.")
    touch_path = session / "touch" / "data.log"
    acceleration = None
    if touch_path.is_file():
        touch = load_log(touch_path)
        time_column = 2  # Packet ID, sender time, receiver time, then taxels.
        acceleration_path = session / "bma400" / "data.log"
        if acceleration_path.parent.is_dir():
            acceleration = load_log(acceleration_path)
            if acceleration.shape[1] != 8:
                raise ValueError(f"Expected eight columns in {acceleration_path}")
        time_label = "Time since first receiver timestamp (s)"
    else:
        touch = load_log(session / "data.log")
        time_column = 1  # Original touch-only format has a single timestamp.
        time_label = "Time since first logged timestamp (s)"

    taxels = touch[:, time_column + 1:]
    if not taxels.shape[1]:
        raise ValueError("Touch log has no taxel columns.")

    first_time = touch[0, time_column]
    if acceleration is not None:
        first_time = min(first_time, acceleration[0, 2])
    spike_path = session / "touch_spikes" / "data.log"
    batches = load_spike_batches(spike_path) if spike_path.parent.is_dir() else None
    if batches is not None and len(batches):
        first_time = min(first_time, batches["rx"].min())
    touch_time = touch[:, time_column] - first_time
    marker = "." if len(touch_time) == 1 else None

    standard_hand = taxels.shape[1] == 192
    touch_rows = 3 if standard_hand else 1
    rows = touch_rows + 2 * (batches is not None) + int(acceleration is not None)
    fig = plt.figure(figsize=(13, 3.1 * rows + 0.7), constrained_layout=True)
    grid = fig.add_gridspec(rows, 2)
    first_axis = None

    if standard_hand:
        for index, (area, channels) in enumerate(HAND_AREAS.items()):
            ax = fig.add_subplot(grid[index // 2, index % 2],
                                 sharex=first_axis, sharey=first_axis)
            if first_axis is None:
                first_axis = ax
            ids = np.arange(channels.start, channels.stop)
            norm = Normalize(ids[0], ids[-1])
            ax.set_prop_cycle(color=plt.cm.viridis(norm(ids)))
            ax.plot(touch_time, taxels[:, channels], linewidth=0.8, marker=marker)
            ax.set_title(area)
            ax.grid(alpha=0.25)
            fig.colorbar(plt.cm.ScalarMappable(norm=norm, cmap="viridis"), ax=ax,
                         label="Taxel ID", ticks=[ids[0], ids[-1]])
            if index % 2 == 0:
                ax.set_ylabel("Compensated taxel value (a.u.)")
    else:
        first_axis = fig.add_subplot(grid[0, :])
        first_axis.plot(touch_time, taxels, linewidth=0.8, marker=marker)
        first_axis.set_title(f"{taxels.shape[1]} taxels")
        first_axis.set_ylabel("Compensated taxel value (a.u.)")
        first_axis.grid(alpha=0.25)

    if batches is not None:
        count_ax = fig.add_subplot(grid[touch_rows, :], sharex=first_axis)
        timing_ax = fig.add_subplot(grid[touch_rows + 1, :], sharex=first_axis)
        plot_spikes(count_ax, timing_ax, batches, first_time, touch_time, readout_ms, shared_clock)

    if acceleration is not None:
        ax = fig.add_subplot(grid[-1, :], sharex=first_axis)
        imu_time = acceleration[:, 2] - first_time
        # The fifth, sixth, and seventh fields are acceleration X, Y, and Z.
        for column, axis in enumerate(("X", "Y", "Z"), start=4):
            ax.plot(imu_time, acceleration[:, column], label=axis, linewidth=1.0,
                    marker="." if len(imu_time) == 1 else None)
        ax.set_title("BMA400 accelerometer")
        ax.set_ylabel("Acceleration (m/s²)")
        ax.legend(ncol=3)
        ax.grid(alpha=0.25)

    title = "Right-hand touch"
    if batches is not None:
        title += " and spikes"
    if acceleration is not None:
        title += " with acceleration"
    fig.suptitle(title)
    fig.supxlabel(time_label)
    output = session / "taxels_by_area.png"
    fig.savefig(output, dpi=180)
    plt.close(fig)
    return output


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path, help="Recording session directory")
    parser.add_argument("--readout-ms", type=float, default=20.0,
                        help="Fixed readout period in ms for count bins and timing reference (default 20)")
    parser.add_argument("--shared-clock", action="store_true",
                        help="Also plot readout-to-recorder delay. Use only when the spike envelope "
                             "and recorder use the same or synchronized clocks.")
    args = parser.parse_args()
    try:
        output = plot_session(args.session, args.readout_ms, args.shared_clock)
    except (OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")
    print(f"Saved plot to {output}")
