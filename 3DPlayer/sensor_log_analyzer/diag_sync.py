#!/usr/bin/env python3
"""
diag_sync.py
============

Capture both sensor samples (+o) and opt_sync anchor events (+a) from the
emitter in mode 7, then render an interactive Plotly chart that shows:

  - The left photodiode signal over time.
  - Vertical RED markers at each detected step_start_us (= what the
    algorithm thinks is a real-frame moment).
  - Vertical BLUE markers at the expected OPEN_LEFT IR-emission time
    for each anchor (= step_start_us + opt_sync_open_offset_us;
    approximated using the post-nudge next_LEFT + ir_frame_delay).
  - GREEN/ORANGE bands for "step in progress" and "LOCKED state".

Usage:
    python3 diag_sync.py /dev/cu.usbmodemXXXX [--seconds 5]
"""

from __future__ import annotations

import argparse
import datetime
import os
import time
import webbrowser

import serial


# -----------------------------------------------------------------------------
# +o sample-line decoder (opt_sync mode 7 step-detection algorithm with EMA).
#
# Field layout in the 10-byte payload (rb = bytes following "+o "):
#   left  (= sample)    : exactly the sample value the algorithm processed
#   right (= baseline)  : current EMA baseline -- red line in chart
#   step_count (rb[2])  : consecutive samples in step direction
#   flags1 bits:
#     0x20 -> step UP in progress (step_dir=UP, count>=2)
#     0x08 -> step_dir == UP this iter
#     0x04 -> step DOWN in progress
#     0x01 -> step_dir == DOWN this iter
#   flags2 bits:
#     0x08 -> LOCKED
#     0x01 -> COASTING
# -----------------------------------------------------------------------------
def decode_opt_event(payload: bytes):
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
    sample     = ((rb[5] & 0x70) >> 4) | ((rb[4] & 0x1F) << 3)
    baseline   = ((rb[4] & 0x60) >> 5) | ((rb[3] & 0x3F) << 2)
    step_count = rb[2] & 0x7F

    step_up_progress   = 1 if (rb[0] & 0x20) else 0
    step_up_this_iter  = 1 if (rb[0] & 0x08) else 0
    step_down_progress = 1 if (rb[0] & 0x04) else 0
    step_down_this_iter= 1 if (rb[0] & 0x01) else 0

    locked   = 1 if (rb[1] & 0x08) else 0
    coasting = 1 if (rb[1] & 0x01) else 0

    return {
        't_us': opt_current_time,
        'sample': sample,
        'baseline': baseline,
        'step_count': step_count,
        # Synthetic sync_state for chart: 0=idle, 1=step_up in progress, 2=step_down
        'sync_state': 1 if step_up_progress else (2 if step_down_progress else 0),
        'is_stable': 0 if (step_up_progress or step_down_progress) else 1,
        'is_in_dip': step_down_progress,
        'is_post_dip': step_up_progress,
        'locked': locked,
        'coasting': coasting,
    }


# +a anchor line format: "+a now,step_start,dir,baseline,sample,delta,pre_next_LEFT,post_next_LEFT"
def parse_anchor_line(text: str):
    if not text.startswith("+a "):
        return None
    payload = text[3:].strip()
    parts = payload.split(",")
    if len(parts) != 8:
        return None
    try:
        return {
            'now_us':         int(parts[0]),
            'step_start_us':  int(parts[1]),
            'dir':            int(parts[2]),       # 1=up, 2=down
            'baseline':       int(parts[3]),
            'sample':         int(parts[4]),
            'delta':          int(parts[5]),
            'pre_next_LEFT':  int(parts[6]),
            'post_next_LEFT': int(parts[7]),
        }
    except ValueError:
        return None


# -----------------------------------------------------------------------------

def capture(port: str, baudrate: int, seconds: float) -> tuple[list, list]:
    ser = serial.Serial(port, baudrate, timeout=0.5)
    time.sleep(2.0)
    ser.reset_input_buffer()

    print(f"Capturing {seconds:.1f} s from {port} ...")
    ser.write(b"10,1\n")
    ser.flush()

    samples: list = []
    anchors: list = []
    other_lines: list = []

    deadline = time.time() + seconds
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
                if rec is not None:
                    samples.append(rec)
            elif text.startswith("+a "):
                rec = parse_anchor_line(text)
                if rec is not None:
                    anchors.append(rec)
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

    print(f"  ... {len(samples)} samples, {len(anchors)} anchors")
    if other_lines:
        print(f"  ... {len(other_lines)} other lines (first 3):")
        for line in other_lines[:3]:
            print(f"      {line}")
    return samples, anchors


# -----------------------------------------------------------------------------

def render_chart(samples: list, anchors: list,
                 ir_frame_delay: int,
                 html_path: str) -> str:
    if not samples:
        print("No samples captured.")
        return ""

    import pandas as pd
    import plotly.graph_objects as go
    from plotly.subplots import make_subplots

    df = pd.DataFrame(samples)
    t0 = df['t_us'].iloc[0]
    df['t_ms'] = (df['t_us'] - t0) / 1000.0

    fig = make_subplots(
        rows=2, cols=1, shared_xaxes=True,
        row_heights=[0.78, 0.22],
        vertical_spacing=0.04,
        subplot_titles=(
            "Photodiode — blau=sample (algo input), rot=plateau_avg (fixiert, KEINE EMA); rote vline=anchor (real refresh), blue dot=expected OPEN_LEFT IR fire",
            "Sync state (0=INIT, 1=STABLE, 2=IN_DIP, 3=POST_DIP) and Lock state",
        ),
    )

    # Sample (= was der Algorithmus pro Iteration verarbeitet hat)
    fig.add_trace(
        go.Scatter(x=df['t_ms'], y=df['sample'],
                   mode='lines',
                   name='sample (algo input)',
                   line=dict(color='#1f77b4', width=1)),
        row=1, col=1,
    )
    # plateau_avg -- FIXIERTE Plateau-Messung (keine EMA). Springt nur
    # auf neuen Wert wenn POST_DIP eine neue Plateau-Messung abschliesst.
    fig.add_trace(
        go.Scatter(x=df['t_ms'], y=df['baseline'],
                   mode='lines',
                   name='plateau_avg (fixed)',
                   line=dict(color='#d62728', width=1.5)),
        row=1, col=1,
    )

    # State Hintergrund-Shading
    ymax = max(df['sample'].max(), df['baseline'].max()) + 5
    fig.add_trace(
        go.Scatter(x=df['t_ms'],
                   y=df['is_in_dip'] * ymax,
                   mode='none',
                   name='IN_DIP',
                   fill='tozeroy',
                   fillcolor='rgba(231, 76, 60, 0.10)',
                   showlegend=True),
        row=1, col=1,
    )
    fig.add_trace(
        go.Scatter(x=df['t_ms'],
                   y=df['is_post_dip'] * ymax,
                   mode='none',
                   name='POST_DIP',
                   fill='tozeroy',
                   fillcolor='rgba(46, 204, 113, 0.10)',
                   showlegend=True),
        row=1, col=1,
    )

    # Anchor markers (red vertical lines on top subplot) at dip_start_us.
    # Annotation shows baseline_before -> baseline_after.
    for a in anchors:
        x = (a['step_start_us'] - t0) / 1000.0
        fig.add_vline(x=x, line=dict(color='#e74c3c', width=1.5, dash='solid'),
                      row=1, col=1)
        fig.add_annotation(
            x=x, y=df['sample'].max() + 3,
            text=f"{a['baseline']}→{a['sample']}",
            showarrow=False,
            font=dict(size=9, color='#c0392b'),
            row=1, col=1,
        )

    # Expected OPEN_LEFT IR fire markers (blue vertical lines).
    # = post-nudge next_LEFT + ir_frame_delay (when the OPEN_LEFT token
    # is actually emitted on the IR LED).
    for a in anchors:
        open_us = a['post_next_LEFT'] + ir_frame_delay
        x = (open_us - t0) / 1000.0
        if x < 0 or x > df['t_ms'].max() + 50:
            continue
        fig.add_vline(x=x, line=dict(color='#3498db', width=1, dash='dot'),
                      row=1, col=1)

    # Lower subplot: sync_state und lock_state
    fig.add_trace(
        go.Scatter(x=df['t_ms'], y=df['sync_state'],
                   mode='lines', name='sync_state (0=TRACK 1=IN_DIP 2=POST)',
                   line=dict(color='#8e44ad', width=1)),
        row=2, col=1,
    )
    fig.add_trace(
        go.Scatter(x=df['t_ms'], y=df['locked'] + 3.5,
                   mode='lines', name='LOCKED',
                   line=dict(color='#27ae60', width=1)),
        row=2, col=1,
    )
    fig.add_trace(
        go.Scatter(x=df['t_ms'], y=df['coasting'] + 5,
                   mode='lines', name='COASTING',
                   line=dict(color='#f39c12', width=1)),
        row=2, col=1,
    )

    fig.update_xaxes(title_text="time since capture start (ms)",
                     rangeslider=dict(visible=True), row=2, col=1)
    fig.update_yaxes(title_text="ADC value (0-255)", row=1, col=1)
    fig.update_yaxes(title_text="flags", row=2, col=1)

    fig.update_layout(
        title=(
            f"opt_sync mode-7 diagnostic — "
            f"{len(samples)} samples, {len(anchors)} anchors"
        ),
        height=900,
        hovermode="x unified",
    )

    fig.write_html(html_path, include_plotlyjs="cdn")
    print(f"Chart saved to {html_path}")
    return html_path


# -----------------------------------------------------------------------------

def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("port", help="Serial port, e.g. /dev/cu.usbmodem144201")
    p.add_argument("--baudrate", type=int, default=115200)
    p.add_argument("--seconds", type=float, default=5.0)
    p.add_argument("--ir-frame-delay", type=int, default=500,
                   help="ir_frame_delay in us, used to compute the expected "
                        "OPEN_LEFT IR fire time from the anchor data. Set to "
                        "match your firmware config (default 500).")
    p.add_argument("--out", default=None, help="Output HTML chart path")
    p.add_argument("--no-open", action="store_true")
    args = p.parse_args()

    timestamp = datetime.datetime.now().strftime("%Y-%m-%d_%H%M%S")
    html_path = args.out or f"{timestamp}_diag_sync.html"

    samples, anchors = capture(args.port, args.baudrate, args.seconds)
    render_chart(samples, anchors, args.ir_frame_delay, html_path)

    if not args.no_open and os.path.exists(html_path):
        webbrowser.open("file://" + os.path.abspath(html_path))


if __name__ == "__main__":
    main()
