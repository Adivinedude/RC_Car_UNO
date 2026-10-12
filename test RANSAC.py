import matplotlib.pyplot as plt

# 1. Your raw debug data points (parsed X, Y)
points = [
    (534, 0),    (526, 92),   (498, 181),  (464, 268),
    (230, 193),  (184, 219),  (147, 255),  (186, 512),
    (92, 523),   (0, 534),    (-93, 526),  (-185, 507),
    (-136, 235), (-175, 208), (-547, 458), (-699, 403),
    (-736, 267), (-711, 125)
]

# Separate X and Y coordinates for plotting
x_pts, y_pts = zip(*points)

# 2. Your RANSAC line segment endpoints
line_start = (534, 0)
line_end = (-699, 403)
line_x = [line_start[0], line_end[0]]
line_y = [line_start[1], line_end[1]]

# 3. Create the plot
plt.figure(figsize=(9, 7))

# Plot the sensor data points
plt.scatter(x_pts, y_pts, color='red', label='Sensor Data Points', zorder=5, edgecolors='black')

# Plot the RANSAC line segment
plt.plot(line_x, line_y, color='blue', linewidth=2.5, label='RANSAC Line Segment', zorder=4)

# Plot the robot location origin
plt.scatter(0, 0, color='green', marker='X', s=150, label='Robot Origin (0,0)', zorder=6)

# Formatting the graph
plt.title('RANSAC Line Alignment with Lidar Coordinates', fontsize=14, fontweight='bold')
plt.xlabel('X Coordinate', fontsize=12)
plt.ylabel('Y Coordinate', fontsize=12)
plt.axhline(0, color='gray', linestyle='--', linewidth=0.5) # X-axis baseline
plt.axvline(0, color='gray', linestyle='--', linewidth=0.5) # Y-axis baseline
plt.grid(True, linestyle=':', alpha=0.6)
plt.legend(loc='upper right')
plt.axis('equal') # Keeps the aspect ratio 1:1 so geometry isn't skewed

# Display the plot
plt.show()
