
import csv
import math
import statistics
import time
from collections import deque
from pathlib import Path

import matplotlib.pyplot as plt
import serial

# -------------------------------
# Configuration
# -------------------------------

PORT = "/dev/ttyACM0"
BAUD_RATE = 115200

TARE_SAMPLES = 30
SMOOTHING_WINDOW = 5

PLOT_WINDOW_S = 60
MAX_PLOT_POINTS = 700
UPDATE_EVERY = 3

CSV_FILE = Path(__file__).with_name("loadcell_data.csv")


# -------------------------------
# Parse Arduino serial data
# -------------------------------

def parse_line(line):
    fields = line.strip().split(",")

    if len(fields) != 3:
        return None

    try:
        millis = int(fields[0])
        raw = float(fields[1])
        distance_cm = float(fields[2])
    except ValueError:
        return None

    return millis, raw, distance_cm


# -------------------------------
# Main program
# -------------------------------

def main():

    with serial.Serial(PORT, BAUD_RATE, timeout=1) as ser:

        time.sleep(2)
        ser.reset_input_buffer()

        print(f"Connected to {PORT}")
        print("Leave loadcell unloaded during tare...")

        # -------------------------------
        # Loadcell tare
        # -------------------------------

        tare_values = []

        while len(tare_values) < TARE_SAMPLES:

            received = parse_line(
                ser.readline().decode("utf-8", errors="ignore")
            )

            if received is not None and math.isfinite(received[1]):
                tare_values.append(received[1])

        zero = statistics.fmean(tare_values)

        print(f"Tare complete: {zero:.1f} counts")

        # -------------------------------
        # Data storage
        # -------------------------------

        times = deque(maxlen=MAX_PLOT_POINTS)
        raw_signals = deque(maxlen=MAX_PLOT_POINTS)
        filtered_signals = deque(maxlen=MAX_PLOT_POINTS)
        distances = deque(maxlen=MAX_PLOT_POINTS)

        smoothing_values = deque(maxlen=SMOOTHING_WINDOW)

        # -------------------------------
        # Create live plots
        # -------------------------------

        plt.ion()

        fig, (ax_loadcell, ax_distance) = plt.subplots(
            2, 1,
            sharex=True,
            figsize=(10, 7),
            constrained_layout=True
        )

        # Loadcell plot
        raw_line, = ax_loadcell.plot(
            [], [],
            label="Loadcell signal",
            alpha=0.5
        )

        filtered_line, = ax_loadcell.plot(
            [], [],
            label="Loadcell, moving average"
        )

        # Ultrasound plot
        distance_line, = ax_distance.plot(
            [], [],
            label="HC-SR04"
        )

        ax_loadcell.set_ylabel(
            "Relative HX711 signal [counts]"
        )

        ax_loadcell.set_title(
            "Loadcell + ultrasound sensor | Live"
        )

        ax_loadcell.legend(loc="upper right")

        ax_distance.set_ylabel("Distance [cm]")
        ax_distance.set_xlabel("Time [s]")
        ax_distance.legend(loc="upper right")

        for ax in (ax_loadcell, ax_distance):
            ax.grid(True)

        # -------------------------------
        # Time initialization
        # -------------------------------

        t0_ms = None
        count = 0
        last_flush = time.monotonic()

        # -------------------------------
        # CSV logging
        # -------------------------------

        with CSV_FILE.open(
            "w",
            newline="",
            encoding="utf-8"
        ) as file:

            writer = csv.writer(file)

            writer.writerow([
                "Time [s]",
                "Raw",
                "Signal",
                "Filtered",
                "Distance [cm]"
            ])

            print(f"Logging to {CSV_FILE}")
            print("Close plot or press Ctrl+C to stop.")

            try:

                while plt.fignum_exists(fig.number):

                    # Read serial data
                    received = parse_line(
                        ser.readline().decode(
                            "utf-8",
                            errors="ignore"
                        )
                    )

                    if received is None:
                        plt.pause(0.01)
                        continue

                    millis, raw, distance_cm = received

                    # Calculate time
                    if t0_ms is None:
                        t0_ms = millis

                    t = (millis - t0_ms) / 1000.0

                    # -------------------------------
                    # Process loadcell
                    # -------------------------------

                    signal = (
                        zero - raw
                        if math.isfinite(raw)
                        else math.nan
                    )

                    if math.isfinite(signal):

                        smoothing_values.append(signal)

                        filtered = statistics.fmean(
                            smoothing_values
                        )

                    else:
                        filtered = math.nan

                    # -------------------------------
                    # Store plot data
                    # -------------------------------

                    times.append(t)
                    raw_signals.append(signal)
                    filtered_signals.append(filtered)
                    distances.append(distance_cm)

                    # -------------------------------
                    # Write CSV
                    # -------------------------------

                    writer.writerow([
                        round(t, 3),

                        raw if math.isfinite(raw) else "",

                        signal if math.isfinite(signal) else "",

                        filtered if math.isfinite(filtered) else "",

                        distance_cm
                        if math.isfinite(distance_cm)
                        else ""
                    ])

                    if time.monotonic() - last_flush > 1:

                        file.flush()
                        last_flush = time.monotonic()

                    # -------------------------------
                    # Update plots
                    # -------------------------------

                    count += 1

                    if count % UPDATE_EVERY == 0:

                        raw_line.set_data(
                            times,
                            raw_signals
                        )

                        filtered_line.set_data(
                            times,
                            filtered_signals
                        )

                        distance_line.set_data(
                            times,
                            distances
                        )

                        for ax in (ax_loadcell, ax_distance):

                            ax.relim()

                            ax.autoscale_view(
                                scalex=False,
                                scaley=True
                            )

                        right = max(PLOT_WINDOW_S, t)

                        ax_distance.set_xlim(
                            max(0, right - PLOT_WINDOW_S),
                            right
                        )

                        plt.pause(0.01)

            except KeyboardInterrupt:
                print("Stopped by user.")

        print(f"CSV saved: {CSV_FILE}")


if __name__ == "__main__":
    main()
