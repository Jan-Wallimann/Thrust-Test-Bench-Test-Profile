"""Plot ESC commands from a PX4 telemetry CSV or a bench CSV.

Bench CSVs use time_s and one or more esc_* columns.
"""


import argparse
import csv
import math
from pathlib import Path

from matplotlib import pyplot as plt


COMMAND_COLUMNS = tuple(
    f"motor_{motor}_esc_command_normalized" for motor in range(1, 5)
)


def choose_csv():
    from tkinter import TclError, Tk, filedialog

    try:
        root = Tk()
        try:
            root.withdraw()
            filename = filedialog.askopenfilename(
                parent=root,
                title="Choose an ESC commands CSV",
                initialdir=Path(__file__).resolve().parent,
                filetypes=[("CSV files", "*.csv"), ("All files", "*.*")],
            )
        finally:
            root.destroy()
    except TclError as error:
        raise ValueError("Could not open the file picker. Pass a CSV path directly.") from error

    return Path(filename) if filename else None


def read_commands(csv_path):
    """Load command samples grouped by the topic that recorded them."""
    samples_by_topic = {}
    with csv_path.open(encoding="utf-8-sig", newline="") as csv_file:
        reader = csv.DictReader(csv_file)
        required = ("elapsed_s", "source_topic", *COMMAND_COLUMNS)
        missing = [name for name in required if name not in (reader.fieldnames or ())]
        if missing:
            raise ValueError(f"Missing CSV columns: {', '.join(missing)}")

        for row in reader:
            try:
                commands = tuple(
                    float(value) if (value := (row[column] or "").strip()) else math.nan
                    for column in COMMAND_COLUMNS
                )
                if not any(map(math.isfinite, commands)):
                    continue  # RPM-only rows have no command samples.
                elapsed = float(row["elapsed_s"] or "")
                if not math.isfinite(elapsed):
                    raise ValueError
            except ValueError as error:
                raise ValueError(
                    f"Invalid time or command value on CSV line {reader.line_num}"
                ) from error
            topic = (row["source_topic"] or "").strip() or "Unknown topic"
            samples_by_topic.setdefault(topic, []).append((elapsed, *commands))

    if not samples_by_topic:
        raise ValueError("The CSV contains no ESC command samples.")
    for samples in samples_by_topic.values():
        samples.sort(key=lambda sample: sample[0])
    return samples_by_topic


def plot_commands(samples_by_topic):
    fig, axes = plt.subplots(5, 1, sharex=True, figsize=(12, 10), layout="constrained")
    motor_axes = axes[:-1]
    combined = axes[-1]

    for topic_index, (topic, samples) in enumerate(samples_by_topic.items()):
        elapsed, *commands_by_motor = zip(*samples)
        for index, (ax, commands) in enumerate(zip(motor_axes, commands_by_motor)):
            ax.plot(
                elapsed, commands, label=topic, linestyle="-", linewidth=1, alpha=0.85
            )
            combined.plot(
                elapsed,
                commands,
                label=f"Motor {index + 1}" if topic_index == 0 else "_nolegend_",
                color=f"C{index}",
                linestyle="-",
                linewidth=1,
                alpha=0.85,
            )

    for motor, ax in enumerate(motor_axes, start=1):
        ax.set_ylabel(f"Motor {motor}")
    for ax in axes:
        ax.grid(alpha=0.25)

    motor_axes[0].legend(loc="upper right")
    combined.set_ylabel("All motors")
    combined.set_xlabel("Elapsed time (s)")
    combined.legend(loc="upper right", ncols=4)
    fig.suptitle("Normalized ESC commands")
    return fig


def read_bench_csv(path):
    with path.open(newline="", encoding="utf-8-sig") as source:
        reader = csv.DictReader(source)
        headers = reader.fieldnames or []
        channels = [name for name in headers if name.startswith("esc_")]
        if "time_s" not in headers or not channels or len(set(headers)) != len(headers):
            raise ValueError("Expected unique CSV columns time_s and one or more esc_* columns.")

        times = []
        commands = {name: [] for name in channels}
        for row in reader:
            try:
                timestamp = float(row["time_s"])
                values = [float(row[name]) if row[name] else None for name in channels]
            except (TypeError, ValueError):
                raise ValueError(f"Invalid numeric value on CSV line {reader.line_num}.") from None
            if not math.isfinite(timestamp) or (times and timestamp < times[-1]):
                raise ValueError(f"Invalid or out-of-order time on CSV line {reader.line_num}.")
            if any(value is not None and not math.isfinite(value) for value in values):
                raise ValueError(f"Non-finite command on CSV line {reader.line_num}.")
            times.append(timestamp)
            for name, value in zip(channels, values):
                commands[name].append(value)

    if not times:
        raise ValueError("The CSV has no samples.")
    return times, commands


def synthetic_bench_data():
    times = [index / 10 for index in range(51)]
    commands = {
        f"esc_{channel}": [
            0.04 * channel if channel / 2 <= time < 4 else 0.0 for time in times
        ]
        for channel in range(1, 5)
    }
    return times, commands


def plot_bench_commands(times, commands, title):
    figure, axes = plt.subplots(figsize=(10, 5), layout="constrained")
    for channel, values in commands.items():
        axes.step(times, values, where="post", label=channel)

    axes.set(title=title, xlabel="Time (s)", ylabel="Normalized ESC command")
    axes.legend()
    axes.grid(alpha=0.25)
    return figure


def plot_csv(csv_path):
    with csv_path.open(encoding="utf-8-sig", newline="") as source:
        headers = csv.DictReader(source).fieldnames or []
    if "elapsed_s" in headers or any(column in headers for column in COMMAND_COLUMNS):
        return plot_commands(read_commands(csv_path))
    times, commands = read_bench_csv(csv_path)
    return plot_bench_commands(times, commands, csv_path.stem)


def enable_time_zoom(figure):
    toolbar = figure.canvas.toolbar
    if toolbar is not None:
        toolbar.push_current()

    def zoom_time(event):
        if event.inaxes is None or event.xdata is None or not event.step:
            return

        left, right = event.inaxes.get_xlim()
        anchor = event.xdata
        scale = 1.25 ** -event.step
        event.inaxes.set_xlim(
            anchor + (left - anchor) * scale,
            anchor + (right - anchor) * scale,
        )
        if toolbar is not None:
            toolbar.push_current()
        figure.canvas.draw_idle()

    figure.canvas.mpl_connect("scroll_event", zoom_time)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("csv", nargs="?", type=Path, help="CSV path (opens a file picker if omitted)")
    source.add_argument("--demo", action="store_true", help="plot synthetic bench data")
    parser.add_argument("-o", "--output", type=Path, help="save the plot to a file")
    args = parser.parse_args()

    try:
        csv_path = args.csv
        if not args.demo and csv_path is None:
            csv_path = choose_csv()
            if csv_path is None:
                return

        if args.output is None:
            plt.switch_backend("TkAgg")
        if args.demo:
            times, commands = synthetic_bench_data()
            figure = plot_bench_commands(times, commands, "Synthetic ESC bench test")
        else:
            figure = plot_csv(csv_path)

        if args.output:
            figure.savefig(args.output, dpi=150)
        else:
            figure.canvas.manager.set_window_title("ESC Commands")
            enable_time_zoom(figure)
            plt.show()
    except (OSError, ValueError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
