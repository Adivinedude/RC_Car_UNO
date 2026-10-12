import sys
import matplotlib.pyplot as plt
from ransac_embedded import MapData, cRansac

# Raw debug points from Lidar
raw_points = [
    (534, 0),    (526, 92),   (498, 181),  (464, 268),
    (230, 193),  (184, 219),  (147, 255),  (186, 512),
    (92, 523),   (0, 534),    (-93, 526),  (-185, 507),
    (-136, 235), (-175, 208), (-547, 458), (-699, 403),
    (-736, 267), (-711, 125)
]

# 1. Reset Map and Load Points (Extracting tuple values explicitly)
MapData.reset()
for idx, pt in enumerate(raw_points):
    MapData.point_list[idx].pos.x = pt[0]
    MapData.point_list[idx].pos.y = pt[1]
    MapData.point_list[idx].active = True

# 2. Setup RANSAC with a 50-unit distance threshold
cRansac.Setup(distance_threshold=50)
cRansac.startProcessing()

# 3. Spin State Machine Loop until it returns to IDLE (0)
loop_count = 0
while cRansac.getState() != 0 and loop_count < 5000:
    cRansac.loop()
    loop_count += 1

print(f"RANSAC finished execution cleanly in {loop_count} steps.\n")

# 4. Post-Processing Console Summary Table
print("=" * 65)
print(f"{'SEGMENT INDEX':<15} | {'START (X, Y)':<18} | {'END (X, Y)':<18}")
print("=" * 65)

segments = []
active_segment_count = 0

for idx, obj in enumerate(MapData.object_list):
    if obj.active:
        active_segment_count += 1
        start_str = f"({obj.begin.x}, {obj.begin.y})"
        end_str = f"({obj.end.x}, {obj.end.y})"
        print(f"Segment {active_segment_count:<7} (obj {idx}) | {start_str:<18} | {end_str:<18}")
        
        # Format explicitly for matplotlib lines: ([x1, x2], [y1, y2])
        segments.append(([obj.begin.x, obj.end.x], [obj.begin.y, obj.end.y]))

if active_segment_count == 0:
    print(" No active line segments were found by the RANSAC algorithm.")
print("=" * 65 + "\n")

# 5. Build the Plot
plt.figure(figsize=(9, 7))

# Plot the Sensor Data
x_pts, y_pts = zip(*raw_points)
plt.scatter(x_pts, y_pts, color='red', label='Sensor Data Points', zorder=5, edgecolors='black')

# Plot the Extracted RANSAC Line Segments
for i, seg in enumerate(segments):
    plt.plot(seg[0], seg[1], linewidth=3.0, label=f'RANSAC Segment {i+1}', zorder=4)

# Plot the Origin Reference
plt.scatter(0, 0, color='green', marker='X', s=150, label='Robot Origin (0,0)', zorder=6)

# Handle hotkeys ('q' or 'escape') to prevent freezing windows on exit
def handle_close_shortcut(event):
    if event.key in ['q', 'escape']:
        plt.close('all')
        sys.exit(0)

fig = plt.gcf()
fig.canvas.mpl_connect('key_press_event', handle_close_shortcut)

# Formatting Graph
plt.title('Embedded C++ RANSAC Simulation Output', fontsize=14, fontweight='bold')
plt.xlabel('X Coordinate', fontsize=12)
plt.ylabel('Y Coordinate', fontsize=12)
plt.axhline(0, color='gray', linestyle='--', linewidth=0.5)
plt.axvline(0, color='gray', linestyle='--', linewidth=0.5)
plt.grid(True, linestyle=':', alpha=0.6)
plt.legend(loc='upper right')
plt.axis('equal')

print("Opening graphical plot... Press 'q' or 'Esc' inside the plot window to exit.")
plt.show()
