import os
import sys

# Catch missing libraries and print user-friendly setup instructions
try:
    import pandas as pd
    import matplotlib.pyplot as plt
except ModuleNotFoundError as e:
    missing_module = str(e).split("'")[-2]
    print("\n" + "!" * 70)
    print(f" ERROR: The required Python library '{missing_module}' is missing.")
    print(" To fix this, please install the required libraries by running:")
    print("\n    pip install pandas matplotlib")
    print("\n (If 'pip' is not recognized, use: python -m pip install pandas matplotlib)")
    print("!" * 70 + "\n")
    sys.exit(1)

# Absolute path to your C++ generated CSV file
CSV_FILE = r"C:\Users\adivi\Documents\school\AUMF1150\RC_Car_UNO\ransac_output.csv"

if not os.path.exists(CSV_FILE):
    print(f"Error: Could not find '{CSV_FILE}'")
    print("Please ensure your C++ application has generated the file.")
    sys.exit(1)

try:
    df = pd.read_csv(CSV_FILE)
except Exception as e:
    print(f"Error reading the CSV file: {e}")
    sys.exit(1)

# 1. Initialize the Plot
plt.figure(figsize=(9, 7))

# 2. Plot Raw Sensor Data Points
points_df = df[df['type'].str.strip().str.lower() == 'point']
if not points_df.empty:
    plt.scatter(
        points_df['x1'], 
        points_df['y1'], 
        color='red', 
        label='Sensor Data Points', 
        zorder=5, 
        edgecolors='black'
    )
else:
    print("Warning: No sensor data points found in CSV.")

# 3. Plot Extracted RANSAC Line Segments
segments_df = df[df['type'].str.strip().str.lower() == 'segment']
if not segments_df.empty:
    for idx, row in enumerate(segments_df.itertuples()):
        plt.plot(
            [row.x1, row.x2], 
            [row.y1, row.y2], 
            linewidth=3.0, 
            label=f'RANSAC Segment {idx + 1}', 
            zorder=4
        )
else:
    print("Notice: No active line segments found in CSV.")

# 4. Plot the Robot Origin Reference
plt.scatter(0, 0, color='green', marker='X', s=150, label='Robot Origin (0,0)', zorder=6)

# 5. Handle Keyboard Shortcuts ('q' or 'escape') to Exit Cleanly
def handle_close_shortcut(event):
    if event.key in ['q', 'escape']:
        plt.close('all')
        sys.exit(0)

fig = plt.gcf()
fig.canvas.mpl_connect('key_press_event', handle_close_shortcut)

# 6. Graph Formatting and Styling
plt.title('RC Car UNO cMapData Visualization', fontsize=14, fontweight='bold')
plt.xlabel('X Coordinate', fontsize=12)
plt.ylabel('Y Coordinate', fontsize=12)
plt.axhline(0, color='gray', linestyle='--', linewidth=0.5)
plt.axvline(0, color='gray', linestyle='--', linewidth=0.5)
plt.grid(True, linestyle=':', alpha=0.6)
plt.legend(loc='upper right')
plt.axis('equal')

print("Opening visual plot... Press 'q' or 'Esc' inside the window to exit.")
plt.show()
