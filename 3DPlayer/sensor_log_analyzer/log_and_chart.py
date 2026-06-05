#!/usr/bin/env python3
"""
log_and_chart.py
================

Capture a few seconds of photodiode samples from the IR emitter over the
serial port, then render an interactive Plotly chart in the browser so we
can inspect what the photodiode is actually seeing.

The chart distinguishes:

  * Left and right photodiode samples over time (in microseconds since
    boot, /1000 = milliseconds for easier reading).
  * Vertical bands marking every IR signal event the emitter says it
    triggered (left/right shutter open / close).

Usage:
    python3 log_and_chart.py PORT [--seconds 5] [--out trace.html]

Examples:
    python3 log_and_chart.py /dev/cu.usbmodem144201
    python3 log_and_chart.py /dev/cu.usbmodem144201 --seconds 10

Requirements:
    pip3 install pyserial pandas plotly
"""

from __future__ import annotations

import argparse
import datetime
import os
import sys
import threading
import time
import webbrowser

import serial

CSV_HEADER = (
    "opt_current_time,left_sensor,right_sensor,duplicate_frames_in_a_row_counter,"
    "opt_block_signal_detection_until,opt_readings_active,"
    "opt_sensor_average_timing_mode_resync,opt_sensor_frametime_average_updated,"
    "opt_reading_triggered_left,left_duplicate_detected,left_duplicate_ignored,left_sent_ir,"
    "opt_reading_triggered_right,right_duplicate_detected,right_duplicate_ignored,right_sent_ir\n"
)

FIELDS = CSV_HEADER.strip().split(",")


def decode_opt_event(payload: bytes) -> dict | None:
    """Decode a 10-byte +o payload into a dict of named values."""
    if len(payload) < 10:
        return None
    rb = payload
    opt_current_time = (
        (rb[9] & 0x7F)
        | ((rb[8] & 0x7F) << 7)
        | ((rb[7] & 0x7F) << 14)
        | ((rb[6] & 0x7F) << 21)
        | ((rb[5] & 0x0F) << 28)
    )
    left_sensor  = ((rb[5] & 0x70) >> 4) | ((rb[4] & 0x1F) << 3)
    right_sensor = ((rb[4] & 0x60) >> 5) | ((rb[3] & 0x3F) << 2)
    duplicate_frames_in_a_row_counter = rb[2] & 0x7F

    opt_duplicate_frame_left  = 1 if (rb[0] & 0x20) else 0
    opt_ignore_duplicate_left = 1 if (rb[0] & 0x10) else 0
    opt_reading_triggered_left  = 1 if (rb[0] & 0x08) else 0
    opt_duplicate_frame_right = 1 if (rb[0] & 0x04) else 0
    opt_ignore_duplicate_right = 1 if (rb[0] & 0x02) else 0
    opt_reading_triggered_right = 1 if (rb[0] & 0x01) else 0

    opt_sensor_average_timing_mode_resync = 1 if (rb[1] & 0x20) else 0
    opt_sensor_frametime_average_updated  = 1 if (rb[1] & 0x10) else 0
    opt_readings_active                   = 1 if (rb[1] & 0x08) else 0
    opt_detected_signal_start_eye         = 1 if (rb[1] & 0x04) else 0
    opt_initiated_sending_ir_signal       = 1 if (rb[1] & 0x02) else 0
    opt_block_signal_detection_until      = 1 if (rb[1] & 0x01) else 0

    left_sent_ir  = 0
    right_sent_ir = 0
    if opt_initiated_sending_ir_signal:
        if opt_detected_signal_start_eye:
            left_sent_ir = 1
        else:
            right_sent_ir = 1

    left_dup_det = 0
    left_dup_ign = 0
    if opt_reading_triggered_left:
        left_dup_det = opt_duplicate_frame_left
        if left_dup_det:
            left_dup_ign = opt_ignore_duplicate_left

    right_dup_det = 0
    right_dup_ign = 0
    if opt_reading_triggered_right:
        right_dup_det = opt_duplicate_frame_right
        if right_dup_det:
            right_dup_ign = opt_ignore_duplicate_right

    return {
        "opt_current_time": opt_current_time,
        "left_sensor": left_sensor,
        "right_sensor": right_sensor,
        "duplicate_frames_in_a_row_counter": duplicate_frames_in_a_row_counter,
        "opt_block_signal_detection_until": opt_block_signal_detection_until,
        "opt_readings_active": opt_readings_active,
        "opt_sensor_average_timing_mode_resync": opt_sensor_average_timing_mode_resync,
        "opt_sensor_frametime_average_updated": opt_sensor_frametime_average_updated,
        "opt_reading_triggered_left": opt_reading_triggered_left,
        "left_duplicate_detected": left_dup_det,
        "left_duplicate_ignored": left_dup_ign,
        "left_sent_ir": left_sent_ir,
        "opt_reading_triggered_right": opt_reading_triggered_right,
        "right_duplicate_detected": right_dup_det,
        "right_duplicate_ignored": right_dup_ign,
        "right_sent_ir": right_sent_ir,
    }


def capture(port: str, baudrate: int, seconds: float, csv_path: str) -> str:
    """Connect, enable stream, read for N seconds, disable stream. Returns csv path."""
    ser = serial.Serial(port, baudrate, timeout=0.5)
    time.sleep(2.0)  # let Pro Micro recover from USB reset
    ser.reset_input_buffer()

    print(f"Capturing {seconds:.1f} s to {csv_path} ...")
    f = open(csv_path, "wt", buffering=1)
    f.write(CSV_HEADER)

    # We tell the firmware to start streaming. In modes where it doesn't
    # natively stream (everything other than mode 0 OPTICAL with the
    # stream toggle flag) the +o lines won't appear, but enabling the
    # flag is harmless.
    ser.write(b"10,1\n")
    ser.flush()

    deadline = time.time() + seconds
    sample_count = 0
    other_lines = []
    try:
        while time.time() < deadline:
            line = ser.readline()
            if not line:
                continue
            try:
                text = line.decode("iso-8859-1").rstrip("\r\n")
            except Exception:
                continue
            if text.startswith("+o "):
                payload = text[3:].encode("iso-8859-1")
                rec = decode_opt_event(payload[:10])
                if rec is None:
                    continue
                f.write(",".join(str(rec[k]) for k in FIELDS) + "\n")
                sample_count += 1
            elif text:
                other_lines.append(text)
    finally:
        try:
            ser.write(b"10,0\n")
            ser.flush()
            time.sleep(0.3)
        except Exception:
            pass
        ser.close()
        f.close()

    print(f"  ... {sample_count} samples written")
    if other_lines:
        print(f"  ... other lines from emitter: {len(other_lines)} (first few:)")
        for line in other_lines[:5]:
            print(f"      {line}")
    return csv_path


def render_chart(csv_path: str, html_path: str) -> str:
    """Read the captured CSV and render an interactive Plotly chart."""
    import pandas as pd
    import plotly.graph_objects as go
    from plotly.subplots import make_subplots

    df = pd.read_csv(csv_path)
    if df.empty:
        print("Empty capture, nothing to plot.")
        return ""

    # Convert microseconds to milliseconds and rebase to 0 for readability.
    t0 = df["opt_current_time"].iloc[0]
    df["t_ms"] = (df["opt_current_time"] - t0) / 1000.0

    fig = make_subplots(rows=2, cols=1, shared_xaxes=True,
                        row_heights=[0.75, 0.25],
                        vertical_spacing=0.04,
                        subplot_titles=("Photodiode samples (8-bit ADC)",
                                        "Emitter events"))

    fig.add_trace(go.Scatter(x=df["t_ms"], y=df["left_sensor"],
                             name="left_sensor", mode="lines",
                             line=dict(color="#1f77b4", width=1)),
                  row=1, col=1)
    fig.add_trace(go.Scatter(x=df["t_ms"], y=df["right_sensor"],
                             name="right_sensor", mode="lines",
                             line=dict(color="#d62728", width=1)),
                  row=1, col=1)

    # Event rows (binary signals stacked on a small y axis)
    flags = [
        ("opt_reading_triggered_left",  "L trigger",  "#2ca02c"),
        ("opt_reading_triggered_right", "R trigger",  "#ff7f0e"),
        ("left_sent_ir",                "L IR fired", "#1f77b4"),
        ("right_sent_ir",               "R IR fired", "#d62728"),
        ("opt_block_signal_detection_until", "block", "#7f7f7f"),
    ]
    for i, (col, label, color) in enumerate(flags):
        if col not in df.columns:
            continue
        y = df[col].astype(float) * (1.0 - i * 0.18) + i * 0.05
        fig.add_trace(go.Scatter(x=df["t_ms"], y=y,
                                 name=label, mode="lines",
                                 line=dict(color=color, width=1)),
                      row=2, col=1)

    fig.update_xaxes(title_text="time (ms since capture start)",
                     rangeslider=dict(visible=True), row=2, col=1)
    fig.update_yaxes(title_text="ADC value (0-255)", row=1, col=1)
    fig.update_yaxes(title_text="event flags", row=2, col=1,
                     showticklabels=False)

    fig.update_layout(
        title=f"Photodiode capture: {os.path.basename(csv_path)}",
        height=750,
        hovermode="x unified",
    )

    fig.write_html(html_path, include_plotlyjs="cdn")
    print(f"Chart saved to {html_path}")
    return html_path


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("port", help="Serial port, e.g. /dev/cu.usbmodem144201")
    p.add_argument("--baudrate", type=int, default=115200)
    p.add_argument("--seconds", type=float, default=5.0,
                   help="Capture duration in seconds (default 5)")
    p.add_argument("--csv", default=None, help="Output CSV file (default: timestamped)")
    p.add_argument("--out", default=None, help="Output HTML chart file (default: timestamped)")
    p.add_argument("--no-open", action="store_true",
                   help="Do not open the chart in the browser after rendering")
    args = p.parse_args()

    timestamp = datetime.datetime.now().strftime("%Y-%m-%d_%H%M%S")
    csv_path = args.csv or f"{timestamp}_capture.csv"
    html_path = args.out or f"{timestamp}_chart.html"

    capture(args.port, args.baudrate, args.seconds, csv_path)
    render_chart(csv_path, html_path)

    if not args.no_open:
        # Open the HTML file in the default browser.
        url = "file://" + os.path.abspath(html_path)
        print(f"Opening {url} ...")
        webbrowser.open(url)


if __name__ == "__main__":
    main()
