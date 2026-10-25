import os
import sys
import re
import time
import argparse
import socket

# Catch missing libraries and print user-friendly setup instructions
try:
    import matplotlib.pyplot as plt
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
DEFAULT_PAYLOAD = '{"N":6,"D1":4000,"D2":0,"D3":100}'
READ_TIMEOUT = 60.0            # Safe fallback exit if stream completely freezes
REFRESH_INTERVAL = 1.0        # Screen update rate in seconds

def parse_log_line(line, points, segments, waypoints, path_nodes, target, current_loc):
    """Processes a single line of log data and updates coordinate datasets using new formats."""
    
    # 1. Parse Target Point: {AP setTarget: 4000, 0}
    if "AP setTarget:" in line:
        match = re.search(r"AP setTarget:\s*(-?\d+),\s*(-?\d+)", line)
        if match:
            target = (int(match.group(1)), int(match.group(2)))
            
    # 2. Parse Raw Sensor Data Points: {Scan Point 0: D: 2.2468  X: 2247 Y: 0 a1: 0 a2: 0}
    elif "Scan Point" in line:
        match = re.search(r"Scan Point \d+:\s*D:\s*[\d\.]+\s+X:\s*(-?\d+)\s+Y:\s*(-?\d+)", line)
        if match:
            points.append((int(match.group(1)), int(match.group(2))))
            
    # 3. Parse RANSAC Line Segments: {new segment: (452 ,0),(326 ,57)}
    elif "new segment:" in line:
        match = re.search(r"new segment:\s*\((-?\d+)\s*,\s*(-?\d+)\),\s*\((-?\d+)\s*,\s*(-?\d+)\)", line)
        if match:
            p1 = (int(match.group(1)), int(match.group(2)))
            p2 = (int(match.group(3)), int(match.group(4)))
            segments.append((p1, p2))
            
    # 4. Parse Generated Waypoints: {WP: 5 NEW (535 ,-38)}
    elif "WP:" in line and "NEW" in line:
        match = re.search(r"WP:\s*\d+\s+NEW\s+\((-?\d+)\s*,\s*(-?\d+)\)", line)
        if match:
            waypoints.append((int(match.group(1)), int(match.group(2))))
            
    # 5. Parse Pathfinder Execution Path Nodes: {Path 1: 0, 0}
    elif "Path " in line and ":" in line:
        match = re.search(r"Path \d+:\s*(-?\d+)\s*,\s*(-?\d+)", line)
        if match:
            path_nodes.append((int(match.group(1)), int(match.group(2))))

    # 6. NEW Parse Current Location: {Current Location: x 0.0051 , y -0.0037}
    # Converts extracted fractional meters directly into mm/units
    elif "Current Location:" in line:
        match = re.search(r"Current Location:\s*x\s*(-?\d+\.\d+)\s*,\s*y\s*(-?\d+\.\d+)", line, re.IGNORECASE)
        if match:
            cx_mm = int(float(match.group(1)) * 1000)
            cy_mm = int(float(match.group(2)) * 1000)
            current_loc[0] = (cx_mm, cy_mm)
            
    return target

class NetworkLineReader:
    """Helper class to buffer TCP socket chunks and yield complete lines of text."""
    def __init__(self, sock):
        self.sock = sock
        self.buffer = b""

    def readline(self):
        self.sock.settimeout(0.1)
        try:
            while b"\n" not in self.buffer:
                data = self.sock.recv(1024)
                if not data:
                    return b""
                self.buffer += data
            line, self.buffer = self.buffer.split(b"\n", 1)
            return line + b"\n"
        except socket.timeout:
            return b""

def main():
    # Setup command-line argument parser
    parser = argparse.ArgumentParser(description="Live MCU spatial telemetry dual-mode real-time plotter.")
    parser.add_argument('--mode', type=str, choices=['serial', 'tcp'], default='serial', help="Data stream source mode (default: serial)")
    parser.add_argument('serial_port', type=str, nargs='?', help="The COM port identifier (Required ONLY if mode is 'serial', e.g., COM12)")
    parser.add_argument('--baud', type=int, default=DEFAULT_BAUD_RATE, help=f"Serial baud rate (default: {DEFAULT_BAUD_RATE})")
    parser.add_argument('--ip', type=str, default=DEFAULT_IP, help=f"Target TCP IP address (default: {DEFAULT_IP})")
    parser.add_argument('--port', type=int, default=DEFAULT_PORT, help=f"Target TCP Port number (default: {DEFAULT_PORT})")
    parser.add_argument('--payload', type=str, default=DEFAULT_PAYLOAD, help="Custom initialization string to send to MCU on boot")
         
    args = parser.parse_args()

    if args.mode == 'serial' and not args.serial_port:
        parser.error("The serial_port positional argument is required when running in '--mode serial'.")

    # Track internal data states
    points, segments, waypoints, path_nodes = [], [], [], []
    target = None
    current_loc = [None] # Wrap in list to mutate reference cleanly inside parsing thread
    stream_device = None
    line_reader = None

    # Handle hardware stream setup based on chosen connection profile
    if args.mode == 'serial':
        print(f"Connecting via SERIAL to port {args.serial_port} at {args.baud} baud...")
        try:
            stream_device = serial.Serial(args.serial_port, args.baud, timeout=0.1)
            time.sleep(2)
            if args.payload:
                print(f"Sending trigger payload to MCU: '{args.payload}'")
                stream_device.write((args.payload + "\n").encode('utf-8'))
                stream_device.flush()
        except Exception as e:
            print(f"Error opening serial port {args.serial_port}: {e}")
            sys.exit(1)
    else:
        print(f"Connecting via TCP/IP Client to socket {args.ip}:{args.port}...")
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.settimeout(READ_TIMEOUT)
            sock.connect((args.ip, args.port))
            stream_device = sock
            line_reader = NetworkLineReader(sock)
            if args.payload:
                print(f"Sending trigger payload to Network Target: '{args.payload}'")
                stream_device.sendall((args.payload + "\n").encode('utf-8'))
        except Exception as e:
            print(f"Error establishing TCP network socket connection to {args.ip}:{args.port}: {e}")
            sys.exit(1)

    # Enable Matplotlib Interactive Engine
    plt.ion()
    fig, ax = plt.subplots(figsize=(7, 5))
         
    # Establish persistent visual chart objects (handles)
    sc_sensor = ax.scatter([], [], color='red', label='Sensor Scans', zorder=5, edgecolors='black', alpha=0.7)
    sc_waypoints = ax.scatter([], [], color='blue', marker='o', s=100, label='Generated Waypoints', zorder=6, edgecolors='white')
    ln_waypoint_path, = ax.plot([], [], color='blue', linestyle=':', alpha=0.4, zorder=3)
    ln_greedy_path, = ax.plot([], [], color='purple', linestyle='-', linewidth=2, marker='s', label='Greedy Search Path', zorder=7)
    sc_origin = ax.scatter([0], [0], color='green', marker='X', s=150, label='Static Origin (0,0)', zorder=8)
    sc_current_loc = ax.scatter([], [], color='limegreen', marker='o', s=130, label='Current Location', zorder=9, edgecolors='black')
    sc_target = ax.scatter([], [], color='gold', marker='*', s=220, label='Global Target', zorder=8, edgecolors='black')
    ln_target_vector, = ax.plot([], [], color='gray', linestyle='--', alpha=0.3, label='Direct Trajectory Vector')

    segment_lines = []

    # Format static plot templates once
    ax.set_title(f'RC Car AutoPilot Live Telemetry Stream ({args.mode.upper()} mode)', fontsize=14, fontweight='bold')
    ax.set_xlabel('X Coordinate (mm/units)', fontsize=12)
    ax.set_ylabel('Y Coordinate (mm/units)', fontsize=12)
    ax.axhline(0, color='black', linestyle='-', linewidth=0.5, alpha=0.3)
    ax.axvline(0, color='black', linestyle='-', linewidth=0.5, alpha=0.3)
    ax.grid(True, linestyle=':', alpha=0.6)
    ax.legend(loc='upper right')
    ax.axis('equal')

    window_open = True
    def handle_close_shortcut(event):
        nonlocal window_open
        if event.key in ['q', 'escape']:
            window_open = False
    fig.canvas.mpl_connect('key_press_event', handle_close_shortcut)

    print("Listening to incoming logs... (Processing stream)")
         
    last_update_time = time.time()
    last_activity_time = time.time()
    
    # Initialize the line counter
    line_counter = 0

    while window_open:
        try:
            if args.mode == 'serial':
                line_bytes = stream_device.readline()
            else:
                line_bytes = line_reader.readline()

            if line_bytes:
                last_activity_time = time.time()
                 
                line = line_bytes.decode('utf-8', errors='ignore').strip()
                if line:
                    # Increment counter and replace the [STREAM] tag with the dynamic counter
                    line_counter += 1
                    print(f"  [{line_counter}] {line}")
                    
                    new_target = parse_log_line(line, points, segments, waypoints, path_nodes, target, current_loc)
                    if new_target:
                        target = new_target
                                         
                    # Termination token handles updated string values as well
                    if "AP Abort" in line:
                        print("Termination statement identified. Forcing final rendering pass.")
                        last_update_time = 0
             
            else:
                if time.time() - last_activity_time > READ_TIMEOUT:
                    print(f"No stream activity for {READ_TIMEOUT}s. Ending live stream capturing window.")
                    break

            # --- TIME GATED REAL-TIME REDRAW RENDERING ENGINE (1 Second Interval) ---
            current_time = time.time()
            if (current_time - last_update_time >= REFRESH_INTERVAL) or (last_update_time == 0):
                last_update_time = current_time
                                 
                if points:
                    sc_sensor.set_offsets(points)
                if target:
                    sc_target.set_offsets([target])
                    # EXPLICIT ELEMENT SEPARATION FIX: Separates tuple coordinates to prevent ValueError
                    ln_target_vector.set_data([0, target[0]], [0, target[1]])
                if current_loc[0] is not None:
                    sc_current_loc.set_offsets([current_loc[0]])
                                 
                while len(segment_lines) < len(segments):
                    new_ln, = ax.plot([], [], color='darkorange', linewidth=3.5, zorder=4)
                    segment_lines.append(new_ln)
                                 
                for idx, (p1, p2) in enumerate(segments):
                    # EXPLICIT ELEMENT SEPARATION FIX: Separates tuples into strict pure-X and pure-Y arrays
                    segment_lines[idx].set_data([p1[0], p2[0]], [p1[1], p2[1]])

                if waypoints:
                    sc_waypoints.set_offsets(waypoints)
                    x_wp, y_wp = zip(*waypoints)
                    ln_waypoint_path.set_data(x_wp, y_wp)

                if path_nodes:
                    x_p, y_p = zip(*path_nodes)
                    ln_greedy_path.set_data(x_p, y_p)

                ax.relim()
                ax.autoscale_view()
                fig.canvas.draw_idle()
                fig.canvas.flush_events()
                                 
                if last_update_time == 0: 
                    break         
        except KeyboardInterrupt:
            print("\nCapture interrupted manually by user.")
            break

    stream_device.close()
         
    print("\nStream finalized. Persistent view active. Close window or press 'q' to exit fully.")
    plt.ioff()
    plt.show()

if __name__ == "__main__":
    main()
