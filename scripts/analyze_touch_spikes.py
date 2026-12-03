#!/usr/bin/env python3
"""Analyze repeated iCub touch recordings against filtered vertical motion.

Expected layout: ROOT/<subexperiment>/[.../]<repetition>/<stream>/data.log.
A flat collection of repetitions or a single repetition is also supported.
Requires NumPy and Matplotlib. The default experiment root is data/experiment_021226.

The repetition is the statistical unit. Each correlation compares FA (RA-I)
spike rate with absolute vertical speed separately for up and down travel.
The exact two-sided sign-flip p-value assumes independent, sign-symmetric
repetition effects under the null. It uses equal repetition weights and at
least three defined correlations. Holm correction covers both directions and
all recorded pressure taxels within a subexperiment. With three or four
usable repetitions, the smallest raw p-value is 0.25 or 0.125 respectively.
collective_correlation.png pools eligible bins across the experiment after
centering firing rate and speed within each repetition and direction. Each
eligible bin contributes to the pooled correlation.
"""

import argparse
import csv
from dataclasses import dataclass
from itertools import product
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator
import numpy as np


# iCub right hand (192-slot layout); see the IIT Reading Raw Tactile Data page
# https://mesh-iit.github.io/documentation/tactile_sensors/software/reading_data/
# The document numbers port positions from 1. Spike taxel IDs start at 0.
HAND_AREAS = {
    "Index": slice(0, 12),
    "Middle": slice(12, 24),
    "Ring": slice(24, 36),
    "Little": slice(36, 48),
    "Thumb": slice(48, 60),
    "Palm": slice(96, 144),
}
PALM_NONPRESSURE_IDS = (107, 119, 131, 139)


def load_touch_times(session):
    """Keep receiver timestamps and the number of ordered touch channels."""
    translate = str.maketrans("()", "  ")
    timestamps = []
    taxels = None
    with (session / "touch" / "data.log").open() as stream:
        for line_num, line in enumerate(stream, 1):
            fields = line.partition("#")[0].rstrip().rstrip("\\").translate(translate).split()
            if not fields:
                continue
            channels = len(fields) - 3
            if channels < 1 or (taxels is not None and channels != taxels):
                raise ValueError(f"Inconsistent touch channels at line {line_num}")
            taxels = channels
            timestamps.append(float(fields[2]))
    return np.asarray(timestamps), taxels


def load_filtered_imu(session, origin):
    path = session / "bma400_filtered" / "data.log"
    delimiters = str.maketrans("()", "  ")
    with path.open() as stream:
        rows = (line.rstrip().rstrip("\\").translate(delimiters) for line in stream)
        log = np.loadtxt(rows, ndmin=2)
    if log.shape[1] != 10 or len(log) < 3:
        raise ValueError(f"{path} requires at least three samples with 10 fields each")
    # Three dumper fields, then Feather time, gravity XYZ, specific force,
    # vertical linear acceleration, and the producer's PC receive time.
    time, acceleration = log[:, 2] - origin, log[:, 8]
    if not np.isfinite(time).all() or not np.isfinite(acceleration).all():
        raise ValueError("Non-finite filtered IMU receiver timestamp or vertical acceleration")
    if np.any(np.diff(time) < 0):
        raise ValueError("Filtered IMU receiver timestamps must be time-ordered")
    unique, first, repeats = np.unique(time, return_index=True, return_counts=True)
    if len(unique) < 3:
        raise ValueError("Need at least three distinct filtered IMU receiver timestamps")
    return unique, np.add.reduceat(acceleration, first) / repeats


def covered_bins(time, edges):
    """Omit any bin overlapping a gap longer than five nominal sample intervals."""
    gaps = np.flatnonzero(np.diff(time) > 5 * np.median(np.diff(time)))
    changes = np.zeros(len(edges), dtype=int)
    starts = np.searchsorted(edges[1:], time[gaps], side="right")
    stops = np.searchsorted(edges[:-1], time[gaps + 1], side="left")
    np.add.at(changes, starts, 1)
    np.add.at(changes, stops, -1)
    return ((edges[:-1] >= time[0]) & (edges[1:] <= time[-1])
            & (changes.cumsum()[:-1] == 0))


def vertical_velocity(time, acceleration):
    """Trapezoidal velocity, anchored at zero at both IMU endpoints."""
    dt = np.diff(time)
    if np.any(dt > 5 * np.median(dt)):
        gap = int(np.argmax(dt))
        raise ValueError(f"IMU gap of {dt[gap]:.3f} s at {time[gap]:.3f} s. "
                         "Motion through this gap is unknown; velocity integration stopped.")
    delta_v = np.cumsum(0.5 * (acceleration[:-1] + acceleration[1:]) * dt)
    offset = delta_v[-1] / (time[-1] - time[0])
    velocity = np.r_[0.0, delta_v] - offset * (time - time[0])
    velocity[-1] = 0.0
    return velocity, offset


def bin_mean(time, signal, edges):
    """Time-weighted mean of a piecewise-linear trace in each bin."""
    slopes = np.diff(signal) / np.diff(time)
    area = np.r_[0, np.cumsum(0.5 * (signal[1:] + signal[:-1]) * np.diff(time))]
    segment = (np.searchsorted(time, edges, side="right") - 1).clip(0, len(slopes) - 1)
    dt = edges - time[segment]
    integral = area[segment] + signal[segment] * dt + 0.5 * slopes[segment] * dt**2
    return np.diff(integral) / np.diff(edges)


def travel_bins(time, velocity, edges, mean_velocity, valid, deadband):
    """Exclude bins that contain a reversal, even if the bin mean has a sign."""
    boundary = np.interp(edges, time, velocity)
    low = np.minimum(boundary[:-1], boundary[1:])
    high = np.maximum(boundary[:-1], boundary[1:])
    indices = np.searchsorted(edges, time, side="right") - 1
    inside = (indices >= 0) & (indices < len(low))
    np.minimum.at(low, indices[inside], velocity[inside])
    np.maximum.at(high, indices[inside], velocity[inside])
    tol = 32 * np.finfo(float).eps * max(1.0, np.max(np.abs(velocity)))
    up = valid & (low >= deadband - tol) & (mean_velocity > deadband + tol)
    down = valid & (high <= -deadband + tol) & (mean_velocity < -deadband - tol)
    return up, down


def load_spikes(path, n_taxels, origin, shared_clock):
    """Keep individual event times relative to the touch receiver origin."""
    translate = str.maketrans("()", "  ")
    batches = []
    fallback = 0
    with path.open() as stream:
        for line_num, line in enumerate(stream, 1):
            fields = line.rstrip().rstrip("\\").translate(translate).split()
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
                fallback += len(time)
            if len(time):
                batches.append(np.column_stack((kind, ids, time)))
    return np.concatenate(batches) if batches else np.empty((0, 3)), fallback


def directional_scores(response, velocity, selected):
    """Correlate per-bin FA rate with speed separately within each direction."""
    strength = np.abs(velocity[selected])
    scores = np.full(response.shape[0], np.nan)
    if len(strength) < 3 or np.allclose(strength, strength[0], rtol=1e-12, atol=1e-14):
        return scores
    centered_strength = strength - strength.mean()
    values = response[:, selected]
    spread = values.max(axis=1) - values.min(axis=1)
    varies = spread > 0
    centered = values[varies] - values[varies].mean(axis=1, keepdims=True)
    denominator = np.linalg.norm(centered, axis=1) * np.linalg.norm(centered_strength)
    scores[varies] = np.clip((centered @ centered_strength) / denominator, -1, 1)
    return scores


def plot_hand_scores(fig, slot, groups, r_up, r_down,
                     title="FA firing rate vs. vertical speed during each direction of travel",
                     ylabel="Pearson r"):
    """Give each anatomical region its own horizontal strip of taxel IDs."""
    if not groups:
        ax = fig.add_subplot(slot)
        ax.set_axis_off()
        ax.text(0.5, 0.5, "No tactile spike events for velocity correlations",
                ha="center", va="center", transform=ax.transAxes)
        return
    panels = slot.subgridspec(2, len(groups), height_ratios=(0.17, 1),
                              width_ratios=[max(10, len(ids)) for _, ids in groups])
    heading = fig.add_subplot(panels[0, :])
    heading.set_axis_off()
    heading.text(0, 0.5, title,
                 transform=heading.transAxes, ha="left", va="center", weight="bold")
    series = (
        (r_up, -0.17, "o", "#0072B2", "Traveling up"),
        (r_down, 0.17, "D", "#C44E15", "Traveling down"),
    )
    handles = [Line2D([], [], marker=marker, color=color, linestyle="none", label=label)
                for _, _, marker, color, label in series]
    heading.legend(handles=handles, loc="center right", ncol=2, frameon=False)
    first = None
    start = 0
    for column, (name, ids) in enumerate(groups):
        ax = fig.add_subplot(panels[1, column], sharey=first)
        positions = np.arange(len(ids))
        rows = slice(start, start + len(ids))
        start += len(ids)
        ax.axhline(0, lw=0.85, color="0.5")
        for values, offset, marker, color, _ in series:
            ax.scatter(positions + offset, values[rows], marker=marker, color=color,
                        s=19, linewidths=0, zorder=3)
        if not (np.isfinite(r_up[rows]).any() or np.isfinite(r_down[rows]).any()):
            ax.text(0.5, 0.68, "Undefined", transform=ax.transAxes,
                    color="0.4", ha="center", fontsize=9)
        ax.set_title(name)
        ax.set_xlim(-0.65, len(ids) - 0.35)
        ax.set_ylim(-1.09, 1.09)
        ax.set_yticks([-1, -0.5, 0, 0.5, 1])
        ax.grid(axis="y", alpha=0.2)
        if first is None:
            first = ax
            ax.set_ylabel(ylabel)
        else:
            ax.tick_params(axis="y", left=False, labelleft=False)
        # Label a subset for legibility; each taxel keeps its own position.
        n_ticks = min(len(ids), max(3, len(ids) // 5 + 1))
        ticks = np.unique(np.linspace(0, len(ids) - 1, n_ticks).round().astype(int))
        ax.set_xticks(ticks)
        ax.set_xticklabels(ids[ticks], fontsize=8)
        ax.set_xticks(positions, minor=True)
        ax.set_xlabel("Taxel ID")


def plot_session(path, trial, groups, ids):
    edges = trial.edges
    fa, sa = trial.counts[:, ids, :]
    r_up, r_down = trial.correlations[:, ids]
    fig = plt.figure(figsize=(max(15.5, 5 + 0.095 * sum(len(ids) for _, ids in groups)), 11), constrained_layout=True)
    fig.suptitle(trial.label)
    grid = fig.add_gridspec(4, 2, width_ratios=(1, 0.022), height_ratios=(1, 1, 0.58, 1))
    axes = [fig.add_subplot(grid[0, 0])]
    for i in (1, 2):
        axes.append(fig.add_subplot(grid[i, 0], sharex=axes[0]))
    cmap = plt.get_cmap("viridis").copy()
    cmap.set_bad("#cccccc")
    for row, (counts, name) in enumerate(((fa, "Fast-adapting (RA-I)"), (sa, "Slowly adapting (SA-II)"))):
        ax = axes[row]
        ax.set_title(f"{name} spike count per tactile taxel")
        ax.tick_params(labelbottom=False)
        ax.set_ylabel("Hand area / taxel ID")
        if not len(counts):
            ax.set_yticks([])
            ax.text(0.5, 0.5, "No tactile spike events in the observed interval",
                    ha="center", va="center", transform=ax.transAxes)
            continue
        blank = ~trial.touch_valid[None, :] & (counts == 0)
        im = ax.imshow(np.ma.array(counts, mask=blank), origin="lower", aspect="auto",
                        interpolation="nearest", cmap=cmap, vmin=0,
                        vmax=max(1, counts.max()),
                        extent=(edges[0], edges[-1], -0.5, len(counts) - 0.5))
        starts = np.cumsum([0] + [len(ids) for _, ids in groups[:-1]])
        ticks = [s + (len(ids) - 1) / 2 for s, (_, ids) in zip(starts, groups)]
        labels = [f"{area}  {ids[0]}–{ids[-1]}" if len(ids) > 1 else f"{area}  {ids[0]}"
                  for area, ids in groups]
        ax.set_yticks(ticks)
        ax.set_yticklabels(labels)
        for start in starts[1:]:
            ax.axhline(start - 0.5, color="white", alpha=0.55, linewidth=0.6)
        bar = fig.colorbar(im, cax=fig.add_subplot(grid[row, 1]))
        bar.set_label("Spikes / bin")
        bar.locator = MaxNLocator(integer=True, nbins=5)
        bar.update_ticks()
    ax = axes[2]
    ax.axhline(0, color="0.55", linewidth=0.8)
    if trial.velocity.size:
        ax.plot(trial.imu_time, trial.velocity, color="#1e5085", linewidth=1.2)
    else:
        ax.text(0.5, 0.5, trial.motion_status, transform=ax.transAxes, ha="center")
    ax.set_title("Estimated vertical velocity · positive is upward")
    ax.set_ylabel("Velocity (m/s)")
    ax.set_xlabel("Time since first touch receiver timestamp (s)")
    ax.set_xlim(edges[0], edges[-1])
    fig.text(0.01, 0.005, "Gray indicates incomplete touch coverage where no spikes were logged.",
             fontsize=9, color="0.35")
    plot_hand_scores(fig, grid[3, :], groups, r_up, r_down)
    fig.savefig(path, dpi=160)
    plt.close(fig)


STREAMS = ("touch", "touch_spikes", "bma400_filtered")
DIRECTIONS = ("up", "down")


@dataclass
class Trial:
    label: str
    origin: float
    edges: np.ndarray
    counts: np.ndarray
    touch_valid: np.ndarray
    fallback_events: int
    imu_time: np.ndarray
    acceleration: np.ndarray
    velocity: np.ndarray
    acceleration_offset: float
    mean_velocity: np.ndarray
    motion_status: str
    direction_bins: np.ndarray
    correlations: np.ndarray


def discover_sessions(root):
    if not root.is_dir():
        raise ValueError(f"Experiment root does not exist: {root}")
    sessions = sorted({path.parent for path in root.rglob("*")
                       if path.name in STREAMS and path.is_dir()})
    if not sessions:
        raise ValueError(f"No YARP recording folders under {root}")
    groups = {}
    for session in sessions:
        parts = session.relative_to(root).parts
        group = parts[0] if len(parts) > 1 else "."
        groups.setdefault(group, []).append(session)
    return groups


def pressure_groups(n_taxels):
    ids = np.arange(n_taxels)
    is_pressure = ~np.isin(ids, PALM_NONPRESSURE_IDS)
    groups = []
    for area, channels in HAND_AREAS.items():
        area_ids = ids[channels][is_pressure[channels]]
        if area_ids.size:
            groups.append((area, area_ids))
    return groups


def analyze_trial(session, label, width, deadband, shared_clock):
    touch, n_taxels = load_touch_times(session)
    if (len(touch) < 2 or not np.isfinite(touch).all()
            or np.any(np.diff(touch) < 0) or touch[-1] == touch[0]):
        raise ValueError("Need time-ordered touch receiver timestamps spanning time")
    origin = touch[0]
    touch = np.unique(touch) - origin
    events, fallback = load_spikes(session / "touch_spikes" / "data.log",
                                  n_taxels, origin, shared_clock)

    # Cover the full touch interval and retain logged spikes at the edges or
    # outside that interval. Only fully covered bins can enter correlations.
    event_times = events[:, 2]
    first = int(np.floor(min(0.0, event_times.min(initial=0.0)) / width))
    stop = int(np.floor(max(touch[-1], event_times.max(initial=0.0)) / width)) + 1
    edges = np.arange(first, stop + 1) * width
    if edges[0] > event_times.min(initial=0.0):
        edges = np.r_[edges[0] - width, edges]
    if edges[-1] <= event_times.max(initial=0.0):
        edges = np.r_[edges, edges[-1] + width]
    counts = np.zeros((2, n_taxels, len(edges) - 1), dtype=np.int32)
    bins = np.searchsorted(edges, event_times, side="right") - 1
    receptor, taxel = events[:, :2].astype(int).T
    np.add.at(counts, (receptor, taxel, bins), 1)
    touch_valid = covered_bins(touch, edges)

    imu_time = acceleration = velocity = np.empty(0)
    offset = np.nan
    mean_velocity = np.full(len(edges) - 1, np.nan)
    direction_bins = np.zeros((2, len(mean_velocity)), dtype=bool)
    motion_status = "ok"
    try:
        imu_time, acceleration = load_filtered_imu(session, origin)
        velocity, offset = vertical_velocity(imu_time, acceleration)
    except (OSError, ValueError) as error:
        motion_status = f"Velocity unavailable ({error})"
    else:
        start = np.searchsorted(edges, imu_time[0], side="left")
        stop = np.searchsorted(edges, imu_time[-1], side="right") - 1
        if start < stop:
            overlap = slice(start, stop)
            imu_edges = edges[start:stop + 1]
            mean_velocity[overlap] = bin_mean(imu_time, velocity, imu_edges)
            direction_bins[:, overlap] = travel_bins(
                imu_time, velocity, imu_edges, mean_velocity[overlap],
                touch_valid[overlap], deadband,
            )
        if not direction_bins.any():
            motion_status = "No complete bins with identifiable travel direction"

    correlations = np.stack([
        directional_scores(counts[0] / width, mean_velocity, active)
        for active in direction_bins
    ])
    return Trial(label, float(origin), edges, counts, touch_valid, fallback,
                 imu_time, acceleration, velocity, offset, mean_velocity,
                 motion_status, direction_bins, correlations)


def repetition_summary(values):
    effects = np.asarray(values)
    effects = effects[np.isfinite(effects)]
    n = len(effects)
    if n == 0:
        return n, np.nan, np.nan, np.nan
    mean = float(effects.mean())
    sd = float(effects.std(ddof=1)) if n >= 2 else np.nan
    p_value = np.nan
    if n >= 3:
        observed = abs(effects.sum())
        extreme = sum(abs(np.dot(signs, effects)) >= observed - 1e-12
                      for signs in product((-1, 1), repeat=n))
        p_value = extreme / (2 ** n)
    return n, mean, sd, p_value


def centered_cross_products(response, velocity, selected):
    """Return cross-products and squared deviations for within-repetition Pearson r."""
    speed = np.abs(velocity[selected]).astype(float, copy=False)
    if len(speed) < 2:
        return np.zeros((3, response.shape[0]))
    speed -= speed[0]
    speed -= speed.mean()
    firing = response[:, selected].astype(float)
    firing -= firing.mean(axis=1, keepdims=True)
    return np.stack((firing @ speed, np.einsum("ij,ij->i", firing, firing),
                     np.full(firing.shape[0], speed @ speed)))


def plot_collective_correlation(path, pooled):
    groups = pressure_groups(pooled.shape[-1])
    ids = np.concatenate([ids for _, ids in groups]) if groups else np.empty(0, dtype=int)
    cross, firing_ss, speed_ss = pooled[:, :, ids].transpose(1, 0, 2)
    denominator = np.sqrt(firing_ss * speed_ss)
    scores = np.full_like(denominator, np.nan)
    np.divide(cross, denominator, out=scores, where=denominator > 0)
    np.clip(scores, -1, 1, out=scores)

    fig = plt.figure(figsize=(max(15.5, 5 + 0.095 * len(ids)), 4.2), constrained_layout=True)
    fig.suptitle("Collective correlation across all subexperiments")
    plot_hand_scores(fig, fig.add_gridspec(1, 1)[0], groups, *scores,
                     title="FA firing rate vs. vertical speed · centered within each repetition",
                     ylabel="Pooled Pearson r")
    fig.savefig(path, dpi=160)
    plt.close(fig)


def holm_adjust(p_values):
    # Undefined tests contribute p=1 to the family size and stay blank in CSV.
    p_values = np.asarray(p_values)
    finite = np.isfinite(p_values)
    order = np.argsort(np.where(finite, p_values, 1.0))
    ranked = np.where(finite[order], p_values[order], 1.0)
    adjusted = np.empty_like(p_values)
    adjusted[order] = np.minimum(1, np.maximum.accumulate(
        ranked * np.arange(len(order), 0, -1)))
    adjusted[~finite] = np.nan
    return adjusted


def write_csv(path, header, rows):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(header)
        for row in rows:
            writer.writerow("" if isinstance(value, (float, np.floating))
                            and not np.isfinite(value) else value for value in row)


def write_results(out, experiment, groups, width, deadband, shared_clock, intermediates):
    recordings, individual, summary = [], [], []
    pooled = np.zeros((len(DIRECTIONS), 3, 0))
    had_errors = False
    for group, sessions in groups.items():
        effects = {}
        for session in sessions:
            relative = session.relative_to(experiment)
            label = relative.as_posix() if relative.parts else experiment.name
            try:
                trial = analyze_trial(session, label, width, deadband, shared_clock)
            except (OSError, ValueError) as error:
                had_errors = True
                recordings.append((group, label, str(error), "", "", "", "", "", "", ""))
                print(f"{label}: {error}")
                continue
            hand = pressure_groups(trial.counts.shape[1])
            ids = np.concatenate([ids for _, ids in hand]) if hand else np.empty(0, dtype=int)
            folder = out / relative
            folder.mkdir(parents=True, exist_ok=True)
            plot_session(folder / "taxel_spikes_and_velocity.png", trial, hand, ids)
            if intermediates:
                np.savez_compressed(
                    folder / "taxel_spike_bins.npz", taxel_ids=np.arange(trial.counts.shape[1]),
                    first_touch_receiver_time_s=trial.origin, edges_touch_s=trial.edges,
                    fa_counts=trial.counts[0], sa_counts=trial.counts[1],
                    touch_valid=trial.touch_valid, imu_elapsed_touch_s=trial.imu_time,
                    filtered_az_m_s2=trial.acceleration, vz_m_s=trial.velocity,
                    endpoint_acceleration_correction_m_s2=trial.acceleration_offset,
                    vz_mean_m_s=trial.mean_velocity, up_bins=trial.direction_bins[0],
                    down_bins=trial.direction_bins[1], r_up=trial.correlations[0],
                    r_down=trial.correlations[1], bin_ms=width * 1000,
                    deadband_m_s=deadband, shared_clock=shared_clock,
                )
            up, down = map(int, trial.direction_bins.sum(axis=1))
            recordings.append((group, label, trial.motion_status, trial.counts.sum(),
                               trial.counts[:, ids].sum(), trial.fallback_events,
                               int(trial.touch_valid.sum()), up, down, trial.acceleration_offset))
            if not trial.velocity.size:
                had_errors = True
                print(f"{label}: {trial.motion_status}")
            n_taxels = trial.counts.shape[1]
            if n_taxels > pooled.shape[-1]:
                pooled = np.pad(pooled, ((0, 0), (0, 0), (0, n_taxels - pooled.shape[-1])))
            for d, direction in enumerate(DIRECTIONS):
                # All bins have the same width, so counts and rates give the same r.
                pooled[d, :, :n_taxels] += centered_cross_products(
                    trial.counts[0], trial.mean_velocity, trial.direction_bins[d],
                )
                for area, area_ids in hand:
                    for taxel in area_ids:
                        result = trial.correlations[d, taxel]
                        key = (direction, area, int(taxel))
                        effects.setdefault(key, []).append(result)
                        individual.append((group, label, *key, (up, down)[d], result))

        group_summary = [(*key, *repetition_summary(values)) for key, values in effects.items()]
        adjusted = holm_adjust([row[-1] for row in group_summary])
        summary.extend((group, *row, p_holm) for row, p_holm in zip(group_summary, adjusted))

    plot_collective_correlation(out / "collective_correlation.png", pooled)
    write_csv(out / "recordings.csv",
              ("subexperiment", "repetition", "motion_status", "recorded_spikes", "plotted_pressure_spikes",
               "fallback_events", "complete_touch_bins", "up_bins", "down_bins", "acceleration_offset_m_s2"),
              recordings)
    write_csv(out / "repetition_correlations.csv",
              ("subexperiment", "repetition", "direction", "hand_area", "taxel_id",
               "direction_bins", "pearson_r"), individual)
    write_csv(out / "subexperiment_inference.csv",
              ("subexperiment", "direction", "hand_area", "taxel_id", "n_defined_repetitions",
               "mean_pearson_r", "sd_pearson_r", "p_sign_flip", "p_holm"), summary)
    return had_errors


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("experiment", nargs="?", type=Path, default=Path("data/experiment_021226"))
    parser.add_argument("--out", type=Path, help="Output directory (default: ROOT/analysis)")
    parser.add_argument("--bin-ms", type=float, default=20, help="Spike bin width (default 20)")
    parser.add_argument("--deadband", type=float, default=0,
                        help="Minimum vertical speed in m/s (default 0)")
    parser.add_argument("--shared-clock", action="store_true",
                        help="Use original per-spike times directly when recorder and producer clocks are synced")
    parser.add_argument("--save-intermediates", action="store_true",
                        help="Also write per-repetition NPZ files with binned data and filtered IMU traces")
    args = parser.parse_args()
    if not np.isfinite(args.bin_ms) or args.bin_ms / 1000 <= 0:
        parser.error("--bin-ms must give a positive finite bin width")
    if not np.isfinite(args.deadband) or args.deadband < 0:
        parser.error("--deadband must be finite and nonnegative")
    try:
        groups = discover_sessions(args.experiment)
        out = args.out if args.out is not None else args.experiment / "analysis"
        out.mkdir(parents=True, exist_ok=True)
        incomplete = write_results(out, args.experiment, groups, args.bin_ms / 1000,
                                   args.deadband, args.shared_clock, args.save_intermediates)
    except (OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")
    print(f"Saved results in {out}")
    return int(incomplete)


if __name__ == "__main__":
    raise SystemExit(main())
