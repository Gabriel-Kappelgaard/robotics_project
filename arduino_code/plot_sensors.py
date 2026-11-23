
import csv
import math
import statistics
import time
from collections import deque
from pathlib import Path

import matplotlib.pyplot as plt
import serial


# ==================================
# CONFIGURATION
# ==================================

PORT = "/dev/ttyACM0"
BAUD_RATE = 115200

TARE_SAMPLES = 30
SMOOTHING_WINDOW = 5

PLOT_WINDOW_S = 60
MAX_PLOT_POINTS = 1000
UPDATE_EVERY = 3

CSV_FILE = Path(__file__).with_name(
    "sensor_data.csv"
)


# ==================================
# READ SERIAL DATA
# ==================================

def parse_line(line):

    if line.startswith("#"):
        return None

    fields = line.strip().split(",")

    if len(fields) != 16:
        return None

    try:
        t_ms = int(fields[0])

        measurements = [
            float(value) for value in fields[1:12]
        ]

        calibration = [
            int(value) for value in fields[12:16]
        ]

        return t_ms, measurements, calibration

    except ValueError:
        return None


# ==================================
# MAIN
# ==================================

def main():

    with serial.Serial(
        PORT, BAUD_RATE, timeout=1
    ) as ser:

        time.sleep(2)
        ser.reset_input_buffer()

        print("Connected to Arduino")
        print("Keep loadcell unloaded during tare")

        # ------------------------------
        # LOADCELL TARE
        # ------------------------------

        tare_values = []

        while len(tare_values) < TARE_SAMPLES:

            line = ser.readline().decode(
                "utf-8", errors="ignore"
            )

            data = parse_line(line)

            if data is None:
                continue

            raw = data[1][0]

            if math.isfinite(raw):
                tare_values.append(raw)

        zero = statistics.fmean(tare_values)

        print(f"Tare complete: {zero:.1f}")

        # ------------------------------
        # DATA STORAGE
        # ------------------------------

        names = [
            "loadcell",
            "filtered",
            "distance",
            "lax", "lay", "laz",
            "heading", "roll", "pitch"
        ]

        times = deque(maxlen=MAX_PLOT_POINTS)

        signals = {
            name: deque(maxlen=MAX_PLOT_POINTS)
            for name in names
        }

        smoothing = deque(
            maxlen=SMOOTHING_WINDOW
        )

        # ------------------------------
        # CREATE FIGURE
        # ------------------------------

        plt.ion()

        fig, axes = plt.subplots(
            4, 1,
            sharex=True,
            figsize=(12, 10),
            constrained_layout=True
        )

        ax_force, ax_dist, ax_acc, ax_angle = axes

        lines = {}

        # Loadcell
        lines["loadcell"], = ax_force.plot(
            [], [], label="Loadcell", alpha=0.5
        )

        lines["filtered"], = ax_force.plot(
            [], [], label="Filtered loadcell"
        )

        ax_force.set_ylabel("HX711 [counts]")
        ax_force.legend()

        # Distance
        lines["distance"], = ax_dist.plot(
            [], [], label="HC-SR04"
        )

        ax_dist.set_ylabel("Distance [cm]")
        ax_dist.legend()

        # Acceleration
        for name, label in [
            ("lax", "X"),
            ("lay", "Y"),
            ("laz", "Z")
        ]:
            lines[name], = ax_acc.plot(
                [], [], label=label
            )

        ax_acc.set_ylabel(
            "Linear acceleration [m/s²]"
        )

        ax_acc.legend()

        # Orientation
        for name, label in [
            ("heading", "Heading"),
            ("roll", "Roll"),
            ("pitch", "Pitch")
        ]:
            lines[name], = ax_angle.plot(
                [], [], label=label
            )

        ax_angle.set_ylabel("Angle [deg]")
        ax_angle.set_xlabel("Time [s]")
        ax_angle.legend()

        for ax in axes:
            ax.grid(True)

        fig.suptitle(
            "Sensor + Robotics | Live sensor data"
        )

        # ------------------------------
        # CSV FILE
        # ------------------------------

        headers = [
            "Time [s]",
            "HX711 Raw",
            "HX711 Signal",
            "HX711 Filtered",
            "Distance [cm]",
            "Accel X [m/s2]",
            "Accel Y [m/s2]",
            "Accel Z [m/s2]",
            "Linear X [m/s2]",
            "Linear Y [m/s2]",
            "Linear Z [m/s2]",
            "Heading [deg]",
            "Roll [deg]",
            "Pitch [deg]",
            "Cal System",
            "Cal Gyro",
            "Cal Accel",
            "Cal Mag"
        ]

        t0_ms = None
        sample_count = 0
        last_flush = time.monotonic()

        with CSV_FILE.open(
            "w", newline="", encoding="utf-8"
        ) as file:

            writer = csv.writer(file)
            writer.writerow(headers)

            print(f"Saving data to: {CSV_FILE}")

            try:

                while plt.fignum_exists(fig.number):

                    line = ser.readline().decode(
                        "utf-8", errors="ignore"
                    )

                    data = parse_line(line)

                    if data is None:
                        plt.pause(0.01)
                        continue

                    t_ms, m, calibration = data

                    (
                        raw, distance,
                        ax, ay, az,
                        lax, lay, laz,
                        heading, roll, pitch
                    ) = m

                    # Time
                    if t0_ms is None:
                        t0_ms = t_ms

                    t = (t_ms - t0_ms) / 1000.0

                    # Loadcell processing
                    signal = (
                        zero - raw
                        if math.isfinite(raw)
                        else math.nan
                    )

                    if math.isfinite(signal):

                        smoothing.append(signal)

                        filtered = statistics.fmean(
                            smoothing
                        )
                    else:
                        filtered = math.nan

                    # Plot values
                    values = {
                        "loadcell": signal,
                        "filtered": filtered,
                        "distance": distance,
                        "lax": lax,
                        "lay": lay,
                        "laz": laz,
                        "heading": heading,
                        "roll": roll,
                        "pitch": pitch
                    }

                    times.append(t)

                    for name in names:
                        signals[name].append(
                            values[name]
                        )

                    # CSV logging
                    writer.writerow([
                        t,
                        raw,
                        signal,
                        filtered,
                        distance,
                        ax, ay, az,
                        lax, lay, laz,
                        heading, roll, pitch,
                        *calibration
                    ])

                    sample_count += 1

                    if time.monotonic() - last_flush > 1:
                        file.flush()
                        last_flush = time.monotonic()

                    # Plot update
                    if sample_count % UPDATE_EVERY == 0:

                        for name in names:
                            lines[name].set_data(
                                times,
                                signals[name]
                            )

                        for ax in axes:
                            ax.relim()
                            ax.autoscale_view(
                                scalex=False,
                                scaley=True
                            )

                        right = max(PLOT_WINDOW_S, t)

                        ax_angle.set_xlim(
                            max(0, right - PLOT_WINDOW_S),
                            right
                        )

                        plt.pause(0.01)

                    # Calibration status
                    if sample_count % 20 == 0:

                        print(
                            f"t={t:.1f}s | "
                            f"Calibration "
                            f"(sys,gyro,accel,mag): "
                            f"{calibration}"
                        )

            except KeyboardInterrupt:
                print("Measurement stopped")

        print(f"Data saved to {CSV_FILE}")


if __name__ == "__main__":
    main()
