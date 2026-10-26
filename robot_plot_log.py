"""
LIVE TELEMETRY STREAM & REAL-TIME SPATIAL DASHBOARD WITH TARGET CONTROLLER
Author: AI Engineering Assistant
Date: October 26 2026

Description: An optimized dual-mode visualization engine with an interactive
sidebar target panel. Features a compressed low-profile window height layout, 
interactive legend toggling, hyper-responsive UI loops, and live log history.
"""

import os
import sys
import re
import time
import argparse
import socket

# Catch missing libraries and print user-friendly setup instructions
try:
    import matplotlib.pyplot as plt
    from matplotlib.widgets import Button, TextBox
    import serial
except ModuleNotFoundError as e:
    missing_module = str(e).split("'")[-2]
    print("\n" + "!" * 70)
    print(f" ERROR: The required Python library '{missing_module}' is missing.")
    print(" To fix this, please install it by running:")
    print("\n    pip install pyserial matplotlib")
    print("\n (If 'pip' is not recognized, use: python -m pip install pyserial matplotlib)")
    print("!" * 70 + "\n")
    sys.exit(1)

# --- GLOBAL CONFIGURATION DEFAULTS ---
DEFAULT_BAUD_RATE = 9600
DEFAULT_IP = '192.168.4.1'
DEFAULT_PORT = 100
REFRESH_INTERVAL = 0.1        # Refresh rate at 10 Hz for smooth rendering

def parse_log_line(line, points, segments, waypoints, path_nodes, target, current_loc, loc_history):
    """Processes a single line of log data and updates coordinate datasets using new formats."""
    has_new_data = False
    
    # 1. Parse Target Point: {AP setTarget: 4000, 0}
    if "AP setTarget:" in line:
        match = re.search(r"AP setTarget:\s*(-?\d+),\s*(-?\d+)", line)
        if match:
            target = (int(match.group(1)), int(match.group(2)))
            has_new_data = True
            
    # 2. Parse Raw Sensor Data Points: {Scan Point 0: D: 2.2468  X: 2247 Y: 0 a1: 0 a2: 0}
    elif "Scan Point" in line:
        match = re.search(r"Scan Point \d+:\s*D:\s*[\d\.]+\s+X:\s*(-?\d+)\s+Y:\s*(-?\d+)", line)
        if match:
            points.append((int(match.group(1)), int(match.group(2))))
            has_new_data = True
            
    # 3. Parse RANSAC Line Segments: {new segment: (452 ,0),(326 ,57)}
    elif "new segment:" in line:
        match = re.search(r"new segment:\s*\((-?\d+)\s*,\s*(-?\d+)\),\s*\((-?\d+)\s*,\s*(-?\d+)\)", line)
        if match:
            p1 = (int(match.group(1)), int(match.group(2)))
            p2 = (int(match.group(3)), int(match.group(4)))
            segments.append((p1, p2))
            has_new_data = True
            
    # 4. Parse Generated Waypoints: {WP: 5 NEW (535 ,-38)}
    elif "WP:" in line and "NEW" in line:
        match = re.search(r"WP:\s*\d+\s+NEW\s+\((-?\d+)\s*,\s*(-?\d+)\)", line)
        if match:
            waypoints.append((int(match.group(1)), int(match.group(2))))
            has_new_data = True
            
    # 5. Parse Pathfinder Execution Path Nodes: {Path 1: 0, 0}
    elif "Path " in line and ":" in line:
        match = re.search(r"Path \d+:\s*(-?\d+)\s*,\s*(-?\d+)", line)
        if match:
            path_nodes.append((int(match.group(1)), int(match.group(2))))
            has_new_data = True

    # 6. Parse Current Location: {Current Location: x 0.0051 , y -0.0037}
    elif "Current Location:" in line:
        match = re.search(r"Current Location:\s*x\s*(-?\d+\.\d+)\s*,\s*y\s*(-?\d+\.\d+)", line, re.IGNORECASE)
        if match:
            cx_mm = int(float(match.group(1)) * 1000)
            cy_mm = int(float(match.group(2)) * 1000)
            current_loc = (cx_mm, cy_mm)
            loc_history.append((cx_mm, cy_mm))
            has_new_data = True
            
    return target, has_new_data
class NetworkLineReader:
    """Helper class to buffer TCP socket chunks and yield complete lines non-blockingly."""
    def __init__(self, sock):
        self.sock = sock
        self.buffer = b""

    def readline(self):
        self.sock.settimeout(0.001)  # Ultra-low timeout prevents UI freezing
        try:
            while b"\n" not in self.buffer and b"}" not in self.buffer:
                data = self.sock.recv(1024)
                if not data:
                    return b""
                self.buffer += data
            
            if b"{Heartbeat}" in self.buffer:
                try:
                    self.sock.sendall(b"{Heartbeat}")
                except Exception:
                    pass
                self.buffer = self.buffer.replace(b"{Heartbeat}", b"")
                if b"\n" not in self.buffer and b"}" not in self.buffer:
                    return b""

            if b"\n" in self.buffer:
                line, self.buffer = self.buffer.split(b"\n", 1)
                if not line.strip(): return b""
                return line + b"\n"
            elif b"}" in self.buffer:
                line, self.buffer = self.buffer.split(b"}", 1)
                if not line.strip(): return b""
                return line + b"}"
        except socket.timeout:
            if b"{Heartbeat}" in self.buffer:
                try:
                    self.sock.sendall(b"{Heartbeat}")
                except Exception:
                    pass
                self.buffer = self.buffer.replace(b"{Heartbeat}", b"")
            if self.buffer.strip():
                line = self.buffer
                self.buffer = b""
                return line
            return b""

def main():
    parser = argparse.ArgumentParser(description="Live MCU spatial telemetry dual-mode real-time plotter.")
    parser.add_argument('--mode', type=str, choices=['serial', 'tcp'], default='serial', help="Data stream source mode (default: serial)")
    parser.add_argument('serial_port', type=str, nargs='?', help="The COM port identifier")
    parser.add_argument('--baud', type=int, default=DEFAULT_BAUD_RATE, help=f"Serial baud rate")
    parser.add_argument('--ip', type=str, default=DEFAULT_IP, help=f"Target TCP IP address")
    parser.add_argument('--port', type=int, default=DEFAULT_PORT, help=f"Target TCP Port number")
         
    args = parser.parse_args()

    if args.mode == 'serial' and not args.serial_port:
        parser.error("The serial_port positional argument is required when running in '--mode serial'.")

    points, segments, waypoints, path_nodes, loc_history = [], [], [], [], []
    target = None
    current_loc = [None] 
    stream_device = None
    line_reader = None

    if args.mode == 'serial':
        print(f"Connecting via SERIAL to port {args.serial_port} at {args.baud} baud...")
        try:
            stream_device = serial.Serial(args.serial_port, args.baud, timeout=0.001)
            time.sleep(2)
        except Exception as e:
            print(f"Error opening serial port {args.serial_port}: {e}")
            sys.exit(1)
    else:
        print(f"Connecting via TCP/IP Client to socket {args.ip}:{args.port}...")
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.connect((args.ip, args.port))
            stream_device = sock
            line_reader = NetworkLineReader(sock)
        except Exception as e:
            print(f"Error establishing TCP network socket connection to {args.ip}:{args.port}: {e}")
            sys.exit(1)
    plt.ion()
    # Height dimension compressed by exactly 25% to open cleanly on low-profile displays
    fig, ax = plt.subplots(figsize=(10, 5.625))
    plt.subplots_adjust(left=0.38, bottom=0.18, top=0.90)
         
    sc_sensor = ax.scatter([], [], color='red', label='Sensor Scans', zorder=5, edgecolors='black', alpha=0.7)
    sc_waypoints = ax.scatter([], [], color='blue', marker='o', s=100, label='Generated Waypoints', zorder=6, edgecolors='white')
    ln_greedy_path, = ax.plot([], [], color='purple', linestyle='-', linewidth=2, marker='s', label='Greedy Search Path', zorder=7)
    ln_odom_trail, = ax.plot([], [], color='limegreen', linestyle='--', linewidth=1.5, alpha=0.8, label='Vehicle Trail', zorder=4)
    sc_origin = ax.scatter([0], [0], color='green', marker='X', s=150, label='Static Origin (0,0)', zorder=8)
    sc_current_loc = ax.scatter([], [], color='limegreen', marker='o', s=130, label='Current Location', zorder=9, edgecolors='black')
    sc_target = ax.scatter([], [], color='gold', marker='*', s=220, label='Global Target', zorder=8, edgecolors='black')
    ln_target_vector, = ax.plot([], [], color='gray', linestyle='--', alpha=0.3, label='Direct Trajectory Vector')

    segment_lines = []
    ax.set_title(f'RC Car AutoPilot Live Telemetry Stream ({args.mode.upper()} mode)', fontsize=12, fontweight='bold')
    ax.set_xlabel('X Coordinate (mm/units)', fontsize=10)
    ax.set_ylabel('Y Coordinate (mm/units)', fontsize=10)
    ax.axhline(0, color='black', linestyle='-', linewidth=0.5, alpha=0.3)
    ax.axvline(0, color='black', linestyle='-', linewidth=0.5, alpha=0.3)
    ax.grid(True, linestyle=':', alpha=0.6)
    
    plot_legend = ax.legend(loc='upper right', fontsize=9)
    legend_visible = True
    ax.axis('equal')
    
    ax.set_xlim(-5000, 5000)
    ax.set_ylim(-5000, 5000)

    # --- TARGET NAVIGATION SIDEBAR CONTROL PANEL ---
    fig.text(0.03, 0.93, 'ROBOT CONTROL PANEL', fontsize=10, fontweight='bold', color='darkred')
    fig.text(0.03, 0.89, "(Press 'L' key to toggle legend)", fontsize=8, color='dimgray')
    
    ax_x = plt.axes([0.12, 0.78, 0.15, 0.045])
    box_x = TextBox(ax_x, 'X: ', initial='2000', label_pad=0.05)
    ax_y = plt.axes([0.12, 0.70, 0.15, 0.045])
    box_y = TextBox(ax_y, 'Y: ', initial='0', label_pad=0.05)
    ax_spd = plt.axes([0.12, 0.62, 0.15, 0.045])
    box_spd = TextBox(ax_spd, 'speed: ', initial='100', label_pad=0.05)
    
    ax_btn_go = plt.axes([0.03, 0.50, 0.24, 0.06])
    btn_go = Button(ax_btn_go, 'Go To X,Y', color='seagreen', hovercolor='forestgreen')
    btn_go.label.set_color('white')
    btn_go.label.set_fontweight('bold')
    
    ax_btn_abort = plt.axes([0.03, 0.41, 0.24, 0.06])
    btn_abort = Button(ax_btn_abort, 'ABORT', color='crimson', hovercolor='red')
    btn_abort.label.set_color('white')
    btn_abort.label.set_fontweight('bold')
    
    status_text = fig.text(0.03, 0.32, 'Status: Connected (Awaiting Command)', fontsize=8, color='blue', wrap=True)
    fig.text(0.03, 0.24, 'LIVE VEHICLE LOGS (LAST 5):', fontsize=8, fontweight='bold', color='black')
    log_feed_text = fig.text(0.03, 0.04, 'No vehicle logs streamed yet...', fontsize=8, color='dimgray', family='monospace', wrap=True)
    log_history_buffer = []

    def transmit_payload(payload_str):
        if not payload_str.strip(): return
        formatted_str = payload_str + "\n"
        try:
            if args.mode == 'serial':
                stream_device.write(formatted_str.encode('utf-8'))
                stream_device.flush()
            else:
                stream_device.sendall(formatted_str.encode('utf-8'))
            status_text.set_text(f"Sent successfully:\n{payload_str}")
            status_text.set_color('forestgreen')
        except Exception as tx_err:
            status_text.set_text(f"Send Error:\n{tx_err}")
            status_text.set_color('crimson')
        fig.canvas.draw_idle()

    btn_go.on_clicked(lambda e: transmit_payload(f'{{"N":6,"D1":{box_x.text},"D2":{box_y.text},"D3":{box_spd.text}}}'))
    btn_abort.on_clicked(lambda e: transmit_payload('{"N":7}'))

    window_open = True
    def handle_keyboard_events(event):
        nonlocal window_open, legend_visible, plot_legend
        if event.key in ['q', 'escape']:
            window_open = False
        elif event.key in ['l', 'L']:
            legend_visible = not legend_visible
            plot_legend.set_visible(legend_visible)
            fig.canvas.draw_idle()
            
    fig.canvas.mpl_connect('key_press_event', handle_keyboard_events)

    print("Listening to incoming logs... (Processing stream)")
    last_update_time = time.time()
    line_counter, last_printed_line = 0, ""

    while window_open:
        try:
            line_bytes = stream_device.readline() if args.mode == 'serial' else line_reader.readline()
            if line_bytes:
                line = line_bytes.decode('utf-8', errors='ignore').strip()
                if line and line != last_printed_line:
                    last_printed_line = line
                    line_counter += 1
                    print(f"  [{line_counter}] {line}")
                    
                    log_history_buffer.append(f"> {line}")
                    if len(log_history_buffer) > 5: log_history_buffer.pop(0)
                    log_feed_text.set_text("\n\n".join(log_history_buffer))
                    
                    new_target, _ = parse_log_line(line, points, segments, waypoints, path_nodes, target, current_loc, loc_history)
                    if new_target: target = new_target
                    if "AP Abort" in line or "Destination reached" in line: last_update_time = 0

            current_time = time.time()
            if (current_time - last_update_time >= REFRESH_INTERVAL) or (last_update_time == 0):
                last_update_time = current_time
                if points: sc_sensor.set_offsets(points)
                if target:
                    sc_target.set_offsets([target])
                    ln_target_vector.set_data([0, target[0]], [0, target[1]])

                if loc_history:
                    sc_current_loc.set_offsets(loc_history)
                    x_hist, y_hist = zip(*loc_history)
                    ln_odom_trail.set_data(x_hist, y_hist)
                                 
                while len(segment_lines) < len(segments):
                    new_ln, = ax.plot([], [], color='darkorange', linewidth=3.5, zorder=4)
                    segment_lines.append(new_ln)
                                 
                for idx, (p1, p2) in enumerate(segments):
                    segment_lines[idx].set_data([p1[0], p2[0]], [p1[1], p2[1]])

                if waypoints: sc_waypoints.set_offsets(waypoints)
                if path_nodes:
                    x_p, y_p = zip(*path_nodes)
                    ln_greedy_path.set_data(x_p, y_p)

                if points or loc_history:
                    ax.relim()
                    ax.autoscale_view()

                fig.canvas.draw_idle()
                if last_update_time == 0: break         
            
            fig.canvas.flush_events()
        except KeyboardInterrupt:
            break

    stream_device.close()
    print("\nStream finalized. Persistent view active. Close window or press 'q' to exit fully.")
    plt.ioff()
    plt.show()

if __name__ == "__main__":
    main()
