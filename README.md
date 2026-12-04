# Robotic Fish and Crab: tracking with OpenCV and a GPS server

Python tools for watching moving robots: color tracking with a camera, a warning when two objects are about to touch, and a ROS 2 node that finds robots close to a collision from the positions a GPS server sends.

<p>
  <img src="docs/images/multi_tracking.gif" alt="Two balloons tracked with ID, X, Y, Z and a direction arrow" width="420">
  <img src="docs/images/color_collision.gif" alt="A red and a blue object get a near-collision, then a collision warning" width="420">
</p>

*Left: `Tracking/Multiple_Tracking.py`. Right: `Color Collision/Color_Collision.py`. Both run unchanged on a made-up test video (see [How the images were made](#how-the-images-were-made)).*

## What is in the repo

| Script | What it does |
|---|---|
| `Tracking/Single_Tracking.py` | Follows the biggest blob of one color (a balloon), guesses its distance from its size and draws its direction. |
| `Tracking/Multiple_Tracking.py` | Same for many blobs at once. Each one keeps an ID between frames and gets X, Y, Z in metres and a 3D direction arrow. Reads a webcam or an IP camera (RTSP / HTTP). |
| `3D_Detection_and_Tracking.py` | The tracker as a small Python API that runs in its own thread: `start()`, `getPosition()`, a callback, and an optional Open3D view. |
| `Color Collision/Color_Collision.py` | Finds a red and a blue object and says **NEAR-COLLISION** when they are closer than 30 px, and **COLLISION!** when they overlap. |
| `Motion Detection/Motion_Detection.py` | Background subtraction: boxes around anything that moves, status *Detected* or *Clear*. |
| `matrix_gps_ros2.py` | ROS 2 node. Reads robot positions from the GPS server and lists the pairs that are close **and** moving towards each other. |

## How it works

### Color tracking and distance

```mermaid
flowchart LR
    A["Camera frame"] --> B["HSV color mask"] --> C["Clean up<br/>(blur, open)"] --> D["Blobs and their size"]
    D --> E["Z = focal × real size / size in pixels"]
    D --> F["Match to last frame's IDs"]
    E --> G["X, Y, Z and direction"]
    F --> G
```

- The mask keeps pixels in one HSV color range (blue by default; red needs two ranges, because red sits at both ends of the hue circle).
- Distance comes from how big the balloon looks: `Z = FOCAL_PIX × D_REAL_M / d_pix`. With `calib.npz` (camera matrix `K` and `dist`) the frame is undistorted first and the real focal length is used.
- `Multiple_Tracking.py` links each blob to the nearest track from the last frame (within 60 px). A track that is not seen for 1 s is dropped.
- The arrow shows the movement over the last 5 samples.

![Multi-object tracking: ID, X, Y and Z in metres and a direction arrow for each balloon](docs/images/multi_tracking.png)

### Collision warning from the GPS server

![Robots 1 and 2 are close and moving towards each other: collision warning. Robots 3 and 4 are close but moving apart: no warning. Robot 5 has low certainty and is ignored.](docs/images/gps_collision.png)

For every pair of robots, `detect_collisions()` checks:

1. **Distance** below `--threshold` (150 by default).
2. **Approaching**: the robots' directions since the last message bring them closer (`--direction-mode approaching`). `any` skips this check, and `sticky` keeps a warning on until the pair is clearly apart again (`--hyst-factor`).
3. **Certainty**: positions under `--min-cert` (0.25) are ignored.

Robots that have not been seen for `--stale-sec` seconds are forgotten. Each tick can be written to `gps_history.log`.

The node accepts three message formats on the topic (`robotPositions` by default):

```text
std_msgs/String   JSON list:  [{"id": 1, "row": 360, "col": 320, "angle": 0.5, "certainty": 0.9}, ...]
std_msgs/String   numbers:    row col angle id certainty  row col angle id certainty ...
Float32MultiArray (--msg-type float32multiarray): the same numbers, 5 per robot
```

## Run it

```bash
pip install -r requirements.txt

python Tracking/Single_Tracking.py
python Tracking/Multiple_Tracking.py --stream 0                     # webcam
python Tracking/Multiple_Tracking.py --stream rtsp://CAMERA_IP:554/... --user USER --password PASS
python "Color Collision/Color_Collision.py" --source 0 --show
python "Motion Detection/Motion_Detection.py"
python 3D_Detection_and_Tracking.py

# ROS 2 (source your ROS 2 setup first)
python matrix_gps_ros2.py --topic robotPositions --threshold 150 --direction-mode approaching
```

Press `q` to close a video window. Set the HSV range, the real balloon size (`D_REAL_M`) and `FOCAL_PIX` at the top of each script.

To find `FOCAL_PIX`: hold the balloon at a known distance `Z`, read its size in pixels `d_pix`, and use `FOCAL_PIX = d_pix × Z / D_REAL_M`.

## How the images were made

No real camera footage is used. A short script drew a test video (blue balloons, a red and a blue block), and the scripts above ran on it **without changes**: only the window was replaced by saving frames. The Z values are therefore made-up numbers. The GPS figure calls `detect_collisions()` from `matrix_gps_ros2.py` on five made-up robot positions.
