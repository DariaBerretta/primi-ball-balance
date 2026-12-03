#!/usr/bin/env python3
"""Plot tactile spike times alongside the corresponding taxel readings.

Find trial folders recursively under data/experiment_021226. Each trial needs
touch/data.log and touch_spikes/data.log. Rank taxels by total logged spike
count separately for RA-I and SA-II and plot up to ten per receptor. Ties are
ordered by taxel ID. Sensor values are the recorded touch-channel values.

Time zero is the first touch receiver timestamp. By default, each spike batch
is anchored to its receiver timestamp while retaining individual event offsets
from the producer's batch timestamp when available.
"""

import argparse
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


def plot_trial(path, label, time, readings, events):
    event_kind, event_taxel = events[:, :2].astype(int).T
    totals = np.zeros((len(RECEPTORS), readings.shape[1]), dtype=np.int64)
    np.add.at(totals, (event_kind, event_taxel), 1)
    top_taxels = np.argsort(-totals, axis=1, kind="stable")[:, :10]
    n_rows = top_taxels.shape[1]
    fig, axes = plt.subplots(n_rows, len(RECEPTORS), sharex=True, squeeze=False,
                             figsize=(14, 2.0 * n_rows + 1.5), layout="constrained")
    fig.suptitle(label, x=0.02, ha="left")
    fig.supxlabel("Time since first touch receiver timestamp (s)")
    fig.supylabel("Touch reading (recorded units)")
    fig.legend(handles=[
        Line2D([], [], color=TOUCH_COLOR, label="Touch reading"),
        Line2D([], [], marker="|", linestyle="none", markersize=11,
               color=SPIKE_COLOR, label="Spike time"),
    ], loc="outside upper right", ncols=2, frameon=False)
    first, last = time[0], time[-1]
    for kind, (name, taxels) in enumerate(zip(RECEPTORS, top_taxels)):
        for row, taxel in enumerate(taxels):
            ax = axes[row, kind]
            track = events[(event_kind == kind) & (event_taxel == taxel), 2]
            count = totals[kind, taxel]
            title = f"Taxel {taxel} · {count} {'spike' if count == 1 else 'spikes'}"
            ax.set_title(f"{name}\n{title}" if row == 0 else title, fontsize=10)
            ax.plot(time, readings[:, taxel], color=TOUCH_COLOR, linewidth=1.0,
                    marker="." if len(time) == 1 else None)
            ax.margins(y=0.16)
            if track.size:
                ax.vlines(track, 0.025, 0.105, transform=ax.get_xaxis_transform(),
                          color=SPIKE_COLOR, linewidth=0.8, alpha=0.8)
                first, last = min(first, track.min()), max(last, track.max())
            ax.yaxis.set_major_locator(MaxNLocator(nbins=3))
            ax.grid(axis="x", alpha=0.18)
    margin = 0.015 * (last - first) if last > first else 0.05
    axes[0, 0].set_xlim(first - margin, last + margin)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("experiment", nargs="?", type=Path, default=Path("data/experiment_021226"))
    parser.add_argument("--out", type=Path, help="Output directory (default: ROOT/spike_tracks)")
    parser.add_argument("--shared-clock", action="store_true",
                        help="Use original per-spike times when recorder and producer clocks are synced")
    args = parser.parse_args()
    out = args.out if args.out is not None else args.experiment / "spike_tracks"
    try:
        sessions = discover_sessions(args.experiment)
    except ValueError as error:
        parser.exit(1, f"{error}\n")

    had_errors = False
    saved = 0
    for session in sessions:
        relative = session.relative_to(args.experiment)
        label = relative.as_posix() if relative.parts else args.experiment.name
        try:
            time, readings = load_touch(session / "touch" / "data.log")
            origin = time[0]
            events = load_spikes(session / "touch_spikes" / "data.log", readings.shape[1],
                                 origin, args.shared_clock)
            folder = out / relative
            folder.mkdir(parents=True, exist_ok=True)
            plot_trial(folder / "spike_tracks_and_touch.png", label, time - origin, readings, events)
            saved += 1
        except (OSError, ValueError) as error:
            had_errors = True
            print(f"{label}: {error}", file=sys.stderr)
    print(f"Saved {saved} of {len(sessions)} trial figures in {out}")
    return int(had_errors)


if __name__ == "__main__":
    raise SystemExit(main())
