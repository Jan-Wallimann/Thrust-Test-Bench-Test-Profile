"""Convert an ESC command CSV to a thrust-bench YAML plan."""

import argparse
import csv
from decimal import Decimal, InvalidOperation
from itertools import groupby, pairwise
from pathlib import Path

PROFILE_COLUMNS = tuple(f"motor_{motor}_esc_command_normalized" for motor in range(1, 5))
BENCH_COLUMNS = tuple(f"esc_{motor}" for motor in range(1, 5))
MAX_HOLD_SECONDS = Decimal(3)
DEFAULT_SCALE = 0.5


def read_samples(path):
    samples = []
    with path.open(newline="", encoding="utf-8-sig") as source:
        reader = csv.DictReader(source)
        headers = set(reader.fieldnames or ())
        if {"elapsed_s", *PROFILE_COLUMNS} <= headers:
            time_field, command_fields = "elapsed_s", PROFILE_COLUMNS
        elif {"time_s", *BENCH_COLUMNS} <= headers:
            time_field, command_fields = "time_s", BENCH_COLUMNS
        else:
            raise ValueError("Expected elapsed_s and four normalized motor columns, or time_s and esc_1 through esc_4.")

        for row in reader:
            raw_values = [(row[field] or "").strip() for field in command_fields]
            if not any(raw_values):
                continue  # RPM-only telemetry rows do not carry commands.
            try:
                time = Decimal(row[time_field] or "")
                values = tuple(Decimal(value) for value in raw_values)
            except InvalidOperation as error:
                raise ValueError(f"Invalid time or missing motor command on CSV line {reader.line_num}.") from error
            if not time.is_finite() or time < 0:
                raise ValueError(f"Expected a finite, nonnegative time on CSV line {reader.line_num}.")
            if any(not value.is_finite() or not -1 <= value <= 1 for value in values):
                raise ValueError(f"Motor commands must be between -1 and 1 on CSV line {reader.line_num}.")
            if samples and time <= samples[-1][0]:
                raise ValueError(f"Command timestamps must increase on CSV line {reader.line_num}.")
            samples.append((time, values))

    if len(samples) < 2:
        raise ValueError("At least two command samples are needed to determine a duration.")
    return samples


def iter_holds(samples):
    """Hold each command until the next change, with the last timestamp as the end."""
    for values, group in groupby(pairwise(samples), key=lambda pair: pair[0][1]):
        duration = sum(next_time - time for (time, _), (next_time, _) in group)
        while duration > MAX_HOLD_SECONDS:
            yield values, MAX_HOLD_SECONDS
            duration -= MAX_HOLD_SECONDS
        yield values, duration


def yaml_number(value):
    number = format(value, "f")
    return number if "." in number else f"{number}.0"


def render_yaml(samples):
    entries = []
    for values, duration in iter_holds(samples):
        active = {motor: value for motor, value in enumerate(values, 1) if value != 0}
        if not active:
            lines = ["- generator: rest"]
        elif len(active) == 1:
            motor, value = next(iter(active.items()))
            lines = ["- generator: single", f"  motor: {motor}", f"  value: {yaml_number(value)}"]
        elif len(set(active.values())) == 1:
            value = next(iter(active.values()))
            lines = [
                "- generator: simultaneous",
                f"  motors: {list(active)}",
                f"  value: {yaml_number(value)}",
            ]
        else:
            lines = ["- generator: independent", "  motor_values:"]
            lines.extend(f"    {motor}: {yaml_number(value)}" for motor, value in active.items())
        lines.append(f"  duration: {yaml_number(duration)}")
        entries.append("\n".join(lines))
    return "\n\n".join(entries) + "\n"


def convert(csv_path, yaml_path, scale=DEFAULT_SCALE):
    scale = Decimal(str(scale))
    if not scale.is_finite() or not 0 <= scale <= 1:
        raise ValueError("Scale factor must be between 0 and 1 (0% to 100%).")
    scaled_samples = (
        (time, tuple(value * scale for value in values))
        for time, values in read_samples(csv_path)
    )
    plan = render_yaml(scaled_samples)
    with yaml_path.open("x", encoding="utf-8", newline="\n") as output:
        output.write(plan)


def pick_and_convert():
    from tkinter import Tk, filedialog, messagebox, simpledialog

    root = Tk()
    try:
        root.withdraw()
        selected = filedialog.askopenfilename(
            parent=root,
            title="Choose an ESC command CSV",
            initialdir=Path(__file__).resolve().parent,
            filetypes=[("CSV files", "*.csv")],
        )
        if not selected:
            return
        percent = simpledialog.askfloat(
            "Scale motor commands",
            "Percentage of the original throttle (0 to 100):",
            parent=root,
            initialvalue=DEFAULT_SCALE * 100,
            minvalue=0,
            maxvalue=100,
        )
        if percent is None:
            return
        scale = Decimal(str(percent)) / 100
        csv_path = Path(selected)
        yaml_path = csv_path.with_suffix(".yaml")
        try:
            convert(csv_path, yaml_path, scale)
        except FileExistsError:
            selected_output = filedialog.asksaveasfilename(
                parent=root,
                title="Choose a new YAML filename",
                initialdir=yaml_path.parent,
                defaultextension=".yaml",
                filetypes=[("YAML files", "*.yaml")],
            )
            if not selected_output:
                return
            yaml_path = Path(selected_output)
            convert(csv_path, yaml_path, scale)
        messagebox.showinfo("Conversion complete", f"Saved {yaml_path}", parent=root)
    except (OSError, ValueError) as error:
        messagebox.showerror("Conversion failed", str(error), parent=root)
    finally:
        root.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", nargs="?", type=Path, help="CSV path (opens a picker if omitted)")
    parser.add_argument("-o", "--output", type=Path, help="new YAML path (defaults to the CSV name with .yaml)")
    parser.add_argument("--scale", type=float, default=DEFAULT_SCALE, help="throttle factor from 0 to 1 (default: 0.5)")
    args = parser.parse_args()

    if args.csv is None:
        if args.output:
            parser.error("--output requires a CSV path")
        pick_and_convert()
        return

    yaml_path = args.output or args.csv.with_suffix(".yaml")
    try:
        convert(args.csv, yaml_path, args.scale)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(f"Saved {yaml_path}")


if __name__ == "__main__":
    main()
