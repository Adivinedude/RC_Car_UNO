"""
LIVE TELEMETRY STREAM & REAL-TIME SPATIAL DASHBOARD WITH TARGET CONTROLLER (AUTO-RECONNECT)
Author: AI Engineering Assistant
Date: November 06 2026
"""

import os
import sys
import re
import time
import argparse
import socket
import numpy as np

try:
    import matplotlib.pyplot as plt
    from matplotlib.widgets import Button, TextBox
    import serial
except ModuleNotFoundError as e:
    missing_module = str(e).split("'")[-2]
    print(f"\nERROR: Missing library '{missing_module}'.")
    print("Run: pip install pyserial matplotlib numpy")
    sys.exit(1)

DEFAULT_BAUD_RATE = 9600
DEFAULT_IP = '192.168.4.1'
DEFAULT_PORT = 100
REFRESH_INTERVAL = 0.05

def parse_log_line(line, points, segments, waypoints, path_nodes, target, current_loc, loc_history):
    has_new_data = False
    
    if "AP setTarget:" in line:
        match = re.search(r"AP setTarget:\s*(-?\d+),\s*(-?\d+)", line)
        if match:
            target = (int(match.group(1)), int(match.group(2)))
            has_new_data = True
            
    elif "Scan Point" in line:
        match = re.search(r"Scan Point \d+:\s*D:\s*[\d\.]+\s+X:\s*(-?\d+)\s+Y:\s*(-?\d+)", line)
        if match:
            points.append((int(match.group(1)), int(match.group(2))))
            has_new_data = True
            
    elif "new segment:" in line:
        match = re.search(r"new segment:\s*\((-?\d+)\s*,\s*(-?\d+)\),\s*\((-?\d+)\s*,\s*(-?\d+)\)", line)
        if match:
            p1 = (int(match.group(1)), int(match.group(2)))
            p2 = (int(match.group(3)), int(match.group(4)))
            segments.append((p1, p2))
            has_new_data = True
            
    elif "WP:" in line and "NEW" in line:
        match = re.search(r"WP:\s*\d+\s+NEW\s+\((-?\d+)\s*,\s*(-?\d+)\)", line)
        if match:
            waypoints.append((int(match.group(1)), int(match.group(2))))
            has_new_data = True
            
    elif "Path " in line and ":" in line:
        match = re.search(r"Path \d+:\s*(-?\d+)\s*,\s*(-?\d+)", line)
        if match:
            path_nodes.append((int(match.group(1)), int(match.group(2))))
            has_new_data = True

    elif "Current Location:" in line:
        match = re.search(r"Current Location:\s*x\s*(-?\d+\.\d+)\s*,\s*y\s*(-?\d+\.\d+)", line, re.IGNORECASE)
        if match:
            cx_mm = int(float(match.group(1)) * 1000)
            cy_mm = int(float(match.group(2)) * 1000)
            current_loc[0] = cx_mm
            current_loc[1] = cy_mm
            loc_history.append((cx_mm, cy_mm))
            has_new_data = True
            
    return target, has_new_data

class RawStreamBuffer:
    def __init__(self):
        self.accumulator = b""

    def push_bytes(self, raw_bytes):
        self.accumulator += raw_bytes

    def get_next_line(self):
        if not self.accumulator:
            return None
        earliest_idx = -1
        delimiter_found = None
        for delim in (b"}", b"\n", b"\0"):
            idx = self.accumulator.find(delim)
            if idx != -1 and (earliest_idx == -1 or idx < earliest_idx):
                earliest_idx = idx
                delimiter_found = delim
        if delimiter_found is None:
            return None
        line_part = self.accumulator[:earliest_idx]
        self.accumulator = self.accumulator[earliest_idx + 1:]
        if delimiter_found == b"}":
            line_part += b"}"
        return line_part
def connect_stream(args):
    """Helper factory to handle targeted connection logic."""
    if args.mode == 'serial':
        print(f"Connecting via SERIAL to port {args.serial_port}...")
        try:
            dev = serial.Serial(args.serial_port, args.baud, timeout=0)
            time.sleep(2)
            return dev
        except Exception as e:
            print(f"Error opening serial port: {e}")
            return None
    else:
        print(f"Connecting via TCP/IP Client to socket {args.ip}:{args.port}...")
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.connect((args.ip, args.port))
            sock.settimeout(0.001)
            return sock
        except Exception as e:
            print(f"Error establishing network socket connection: {e}")
            return None

def main():
    parser = argparse.ArgumentParser(description="Live MCU spatial telemetry dual-mode real-time plotter.")
    parser.add_argument('--mode', type=str, choices=['serial', 'tcp'], default='serial')
    parser.add_argument('serial_port', type=str, nargs='?')
    parser.add_argument('--baud', type=int, default=DEFAULT_BAUD_RATE)
    parser.add_argument('--ip', type=str, default=DEFAULT_IP)
    parser.add_argument('--port', type=int, default=DEFAULT_PORT)
    args = parser.parse_args()

    if args.mode == 'serial' and not args.serial_port:
        parser.error("The serial_port argument is required when running in '--mode serial'.")

    points, segments, waypoints, path_nodes, loc_history = [], [], [], [], []
    target = None
    current_loc = [0, 0]
    stream_device = None

    plt.ion()
    fig, ax = plt.subplots(figsize=(10, 5.625))
    plt.subplots_adjust(left=0.38, bottom=0.18, top=0.90)
         
    sc_sensor = ax.scatter([], [], color='red', label='Sensor Scans', zorder=5, edgecolors='black', alpha=0.7)
    sc_waypoints = ax.scatter([], [], color='blue', marker='o', s=100, label='Waypoints', zorder=6, edgecolors='white')
    ln_greedy_path, = ax.plot([], [], color='purple', linestyle='-', linewidth=2, marker='s', label='Search Path', zorder=7)
    ln_odom_trail, = ax.plot([], [], color='limegreen', linestyle='--', linewidth=1.5, alpha=0.8, label='Vehicle Trail', zorder=4)
    sc_origin = ax.scatter([0], [0], color='green', marker='X', s=150, label='Static Origin (0,0)', zorder=8)
    sc_current_loc = ax.scatter([], [], color='limegreen', marker='o', s=130, label='Current Loc', zorder=9, edgecolors='black')
    sc_target = ax.scatter([], [], color='gold', marker='*', s=220, label='Global Target', zorder=8, edgecolors='black')
    ln_target_vector, = ax.plot([], [], color='gray', linestyle='--', alpha=0.3, label='Trajectory Vector')

    segment_lines = []
    ax.set_title(f'RC Car AutoPilot Live Telemetry ({args.mode.upper()} mode)', fontsize=12, fontweight='bold')
    ax.set_xlabel('X Coordinate (mm/units)', fontsize=10)
    ax.set_ylabel('Y Coordinate (mm/units)', fontsize=10)
    ax.axhline(0, color='black', linestyle='-', linewidth=0.5, alpha=0.3)
    ax.axvline(0, color='black', linestyle='-', linewidth=0.5, alpha=0.3)
    ax.grid(True, linestyle=':', alpha=0.6)
    
    plot_legend = ax.legend(loc='upper right', fontsize=9)
    legend_visible = False
    plot_legend.set_visible(legend_visible)
    ax.set_aspect('equal', adjustable='box')
    ax.set_xlim(-5000, 5000)
    ax.set_ylim(-5000, 5000)

    fig.text(0.03, 0.93, 'ROBOT CONTROL PANEL', fontsize=10, fontweight='bold', color='darkred')
    fig.text(0.03, 0.89, "(Press 'L' key to toggle legend)", fontsize=8, color='dimgray')
    
    box_x = TextBox(plt.axes([0.12, 0.78, 0.15, 0.045]), 'X: ', initial='1500', label_pad=0.05)
    box_y = TextBox(plt.axes([0.12, 0.70, 0.15, 0.045]), 'Y: ', initial='0', label_pad=0.05)
    box_spd = TextBox(plt.axes([0.12, 0.62, 0.15, 0.045]), 'speed: ', initial='150', label_pad=0.05)
    btn_go = Button(plt.axes([0.03, 0.52, 0.24, 0.055]), 'Go To X,Y', color='seagreen', hovercolor='forestgreen')
    btn_go.label.set_color('white'); btn_go.label.set_fontweight('bold')
    
    btn_abort = Button(plt.axes([0.03, 0.44, 0.24, 0.055]), 'ABORT', color='crimson', hovercolor='red')
    btn_abort.label.set_color('white'); btn_abort.label.set_fontweight('bold')

    btn_clear = Button(plt.axes([0.03, 0.36, 0.24, 0.055]), 'CLEAR DATA', color='goldenrod', hovercolor='darkgoldenrod')
    btn_clear.label.set_color('white'); btn_clear.label.set_fontweight('bold')
    
    status_text = fig.text(0.03, 0.29, 'Status: Disconnected (Retrying...)', fontsize=8, color='crimson', wrap=True)
    fig.text(0.03, 0.22, 'LIVE VEHICLE LOGS (LAST 5):', fontsize=8, fontweight='bold', color='black')
    log_feed_text = fig.text(0.03, 0.02, 'No vehicle logs streamed yet...', fontsize=8, color='dimgray', family='monospace', wrap=True)
    log_history_buffer = []
    chunk_reader = RawStreamBuffer()

    def transmit_payload(payload_str):
        if not stream_device:
            status_text.set_text("Send Error: Not Connected")
            status_text.set_color('crimson')
            fig.canvas.draw_idle()
            return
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

    def handle_go_button(event):
        try:
            tx = float(box_x.text)
            ty = float(box_y.text)
        except ValueError:
            status_text.set_text("Input Error: Invalid X/Y values.")
            status_text.set_color('crimson')
            fig.canvas.draw_idle()
            return
            
        cx, cy = current_loc[0], current_loc[1]
        x_min, x_max = min(cx, tx), max(cx, tx)
        y_min, y_max = min(cy, ty), max(cy, ty)
        
        x_pad = max(abs(x_max - x_min) * 0.20, 500.0)
        y_pad = max(abs(y_max - y_min) * 0.20, 500.0)
        
        ax.set_xlim(x_min - x_pad, x_max + x_pad)
        ax.set_ylim(y_min - y_pad, y_max + y_pad)
        
        transmit_payload(f'{{"N":6,"D1":{box_x.text},"D2":{box_y.text},"D3":{box_spd.text}}}')

    btn_go.on_clicked(handle_go_button)
    btn_abort.on_clicked(lambda e: transmit_payload('{"N":7}'))

    def clear_collected_data(event):
        points.clear(); segments.clear(); waypoints.clear(); path_nodes.clear(); loc_history.clear()
        sc_sensor.set_offsets(np.empty((0, 2)))
        sc_waypoints.set_offsets(np.empty((0, 2)))
        ln_greedy_path.set_data([], [])
        ln_odom_trail.set_data([], [])
        sc_current_loc.set_offsets(np.empty((0, 2)))
        for line in segment_lines:
            line.remove()
        segment_lines.clear()
        status_text.set_text("Local telemetry cache cleared.")
        status_text.set_color('purple')
        fig.canvas.draw_idle()

    btn_clear.on_clicked(clear_collected_data)

    window_open = True
    def handle_keyboard_events(event):
        nonlocal window_open, legend_visible, plot_legend
        if event.key in ['q', 'escape']: window_open = False
        elif event.key in ['l', 'L']:
            legend_visible = not legend_visible
            plot_legend.set_visible(legend_visible)
            fig.canvas.draw_idle()
            
    fig.canvas.mpl_connect('key_press_event', handle_keyboard_events)
    print("Listening to incoming logs... (Processing stream)")
    last_update_time = time.time()
    line_counter, last_printed_line = 0, ""
    last_reconnect_attempt = 0

    while window_open:
        try:
            if stream_device is None:
                if time.time() - last_reconnect_attempt > 2.0:
                    last_reconnect_attempt = time.time()
                    stream_device = connect_stream(args)
                    if stream_device:
                        status_text.set_text("Status: Connected (Awaiting Command)")
                        status_text.set_color('blue')
                        fig.canvas.draw_idle()
                fig.canvas.flush_events()
                time.sleep(0.01)
                continue

            data_chunk = b""
            connection_dropped = False
            try:
                if args.mode == 'serial':
                    data_chunk = stream_device.read(2048)
                else:
                    data_chunk = stream_device.recv(2048)
                    if not data_chunk:
                        connection_dropped = True
            except socket.timeout:
                pass
            except (ConnectionAbortedError, ConnectionResetError, OSError, serial.SerialException):
                connection_dropped = True

            if connection_dropped:
                print("\n[Connection lost. Reconnecting in 2 seconds...]")
                status_text.set_text("Status: Lost Connection. Retrying...")
                status_text.set_color('crimson')
                fig.canvas.draw_idle()
                try:
                    stream_device.close()
                except Exception:
                    pass
                stream_device = None
                continue

            if data_chunk:
                chunk_reader.push_bytes(data_chunk)

            while True:
                line_bytes = chunk_reader.get_next_line()
                if not line_bytes: break
                
                if b"Heartbeat" in line_bytes:
                    try:
                        if args.mode == 'serial': stream_device.write(b"{Heartbeat}")
                        else: stream_device.sendall(b"{Heartbeat}")
                    except Exception: pass
                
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

                fig.canvas.draw_idle()
                if last_update_time == 0: break         
            fig.canvas.flush_events()
        except KeyboardInterrupt:
            break

    if stream_device:
        stream_device.close()
    print("\nStream finalized. Persistent view active.")
    plt.ioff(); plt.show()

if __name__ == "__main__":
    main()
