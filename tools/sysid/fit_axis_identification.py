"""Fit the output-shaft model torque = J * rate_dot + B * rate + bias from an axis trial."""

import argparse
import bisect
import csv
import math
import struct
from pathlib import Path

FIELDS = (
    "time_ms", "motion_rx_ms", "torque_rx_ms", "position_rad",
    "rate_rad_s", "command_nm", "feedback_nm", "excitation_nm",
)
RECORD = struct.Struct("<IIIfffff")
TICK_MASK = 0xFFFFFFFF


def read_samples(path):
    if path.suffix.lower() == ".csv":
        with path.open(newline="", encoding="utf-8-sig") as stream:
            return [
                tuple(int(row[name]) if index < 3 else float(row[name])
                      for index, name in enumerate(FIELDS))
                for row in csv.DictReader(stream)
            ]
    return list(RECORD.iter_unpack(path.read_bytes()))


def series(samples, basis, command_delay_ms):
    origin = samples[0][0]
    motion, torque = {}, {}
    previous_ms = -1
    for time_ms, motion_ms, torque_ms, position, rate, command, feedback, excitation in samples:
        elapsed = (time_ms - origin) & TICK_MASK
        motion_age = (time_ms - motion_ms) & TICK_MASK
        torque_age = (time_ms - torque_ms) & TICK_MASK
        if elapsed <= previous_ms or max(motion_age, torque_age) >= 50:
            raise ValueError("sample timestamps must advance and both streams must be fresh")
        if not all(map(math.isfinite, (position, rate, command, feedback, excitation))):
            raise ValueError("non-finite sample")
        previous_ms = elapsed
        motion[elapsed - motion_age] = rate
        if basis == "command":
            torque[elapsed + command_delay_ms] = command
        else:
            torque[elapsed - torque_age] = feedback
    return sorted(motion.items()), sorted(torque.items())


def integrated_windows(motion, torque, window_ms):
    torque_times = [point[0] for point in torque]
    start = 0
    rows = []
    for end in range(1, len(motion)):
        left, rate0 = motion[start]
        right, rate1 = motion[end]
        if right - left < window_ms:
            continue
        index = bisect.bisect_right(torque_times, left) - 1
        if index >= 0 and right <= torque_times[-1]:
            rate_area = sum(
                0.5 * (b[0] - a[0]) * (a[1] + b[1])
                for a, b in zip(motion[start:end], motion[start + 1:end + 1])
            )
            torque_area = 0.0
            cursor = left
            while cursor < right:
                edge = min(right, torque_times[index + 1])
                torque_area += (edge - cursor) * torque[index][1]
                cursor = edge
                index += 1
            duration_ms = right - left
            # Divide by duration so the held-out residual is in N.m.
            rows.append((left, right, 1000.0 * (rate1 - rate0) / duration_ms,
                         rate_area / duration_ms, torque_area / duration_ms))
        start = end
    return rows


def fit(rows):
    count = len(rows)
    if count < 10:
        raise ValueError("not enough integration windows")
    mean_x, mean_y, mean_z = (sum(row[i] for row in rows) / count for i in (2, 3, 4))
    centered = [(x - mean_x, y - mean_y, z - mean_z) for _, _, x, y, z in rows]
    xx = sum(x*x for x, _, _ in centered)
    yy = sum(y*y for _, y, _ in centered)
    xy = sum(x*y for x, y, _ in centered)
    xz = sum(x*z for x, _, z in centered)
    yz = sum(y*z for _, y, z in centered)
    determinant = xx * yy - xy * xy
    if xx < 1e-10 or yy < 1e-10 or determinant <= 1e-4 * xx * yy:
        raise ValueError("insufficient independent velocity and acceleration excitation")
    inertia = (xz * yy - yz * xy) / determinant
    damping = (yz * xx - xz * xy) / determinant
    return inertia, damping, mean_z - inertia * mean_x - damping * mean_y


def rms(rows, model):
    inertia, damping, bias = model
    return math.sqrt(sum((inertia*x + damping*y + bias - z)**2 for _, _, x, y, z in rows) / len(rows))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("capture", type=Path, help="binary sample array or CSV with the documented field names")
    cli.add_argument("--basis", choices=("command", "feedback"), required=True)
    cli.add_argument("--command-delay-ms", type=int, default=0, help="fixed delay for command basis")
    cli.add_argument("--window-ms", type=int, default=80)
    cli.add_argument("--csv", type=Path, help="optionally export the original samples as CSV")
    args = cli.parse_args()
    if args.window_ms <= 0 or args.command_delay_ms < 0 or (args.basis == "feedback" and args.command_delay_ms):
        cli.error("positive window required; nonnegative command delay only applies to command basis")
    try:
        samples = read_samples(args.capture)
        if len(samples) < 30:
            raise ValueError("capture is too short")
        if args.csv:
            with args.csv.open("x", newline="", encoding="utf-8") as stream:
                writer = csv.writer(stream)
                writer.writerow(FIELDS)
                writer.writerows(samples)
        motion, torque = series(samples, args.basis, args.command_delay_ms)
        rows = integrated_windows(motion, torque, args.window_ms)
        midpoint = ((samples[-1][0] - samples[0][0]) & TICK_MASK) / 2
        first = [row for row in rows if row[1] <= midpoint]
        second = [row for row in rows if row[0] >= midpoint]
        first_model, second_model = fit(first), fit(second)
        j, b, bias = fit(first + second)
    except (KeyError, OSError, ValueError, struct.error) as error:
        cli.error(str(error))
    print(f"{args.basis}: J={j:.6g} kg m^2, B={b:.6g} N m s/rad, bias={bias:.6g} N m")
    print(f"J halves: {first_model[0]:.6g}, {second_model[0]:.6g}; B halves: {first_model[1]:.6g}, {second_model[1]:.6g}")
    print(f"Cross-check RMS: fit first -> second {rms(second, first_model):.6g} N m; "
          f"fit second -> first {rms(first, second_model):.6g} N m")
    print(f"Integration windows: {len(first)} + {len(second)}")
    if j <= 0 or b < 0 or min(first_model[0], second_model[0]) <= 0:
        print("Physical fit check failed; inspect timing, excitation and model mismatch.")
    print("Equivalent parameters in the chosen torque scale. Check a repeat run before use.")


if __name__ == "__main__":
    main()
