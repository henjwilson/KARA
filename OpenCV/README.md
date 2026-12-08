# Table vision → robot coordinates

The modules here turn the fixed camera's view into robot WRF coordinates. The
KARA workstation (`launch_kara_gui.py`) runs them. Nothing here opens a window
or talks to the arm by itself.

| Module | What it does |
|---|---|
| `table_map.py` | ArUco detection, table calibration, refinement, block tracking |
| `table_fit.py` | The marker-square fit behind calibration |
| `cube_pose.py` | A 3D cube fitted to each block's outline: position, angle, stack level |
| `util.py` | Color segmentation and block angles |
| `drop_pairs.py` | Keeps drop-calibration pairs valid across recalibrations |
| `placement.py` | Pick planning: IK, gripper heading, the drop correction |
| `reach_map.py` | Which table pixels the arm can reach (`reach_map.npz`) |
| `workspace.py` | Stack and tower bookkeeping |
| `camera_controls.py` | UVC exposure and focus over USB |

Data kept here: `table_calibration.json` (the active calibration, with the
drop pairs it uses), `table_calibration.before_touch.json` (an older
calibration kept for reference) and `reach_map.npz`. Rebuilding the reach map
from the Workspace page first copies the old one to `reach_map.previous.npz`.
Saved poses and drop-calibration rows go to `programs/cartesian_coords.csv`.

## Calibrate the table

Put ArUco markers **2, 5, 8 and 11** flat on the table, spread around the work
area. Open **Calibrate**, check the marker dictionary (default `4X4_50`) and
that all four IDs show as visible, then press **Calibrate table** (or **T**
twice). The robot WRF coordinates of the marker
centers are `MARKER_ROBOT_COORDS_MM` in `table_map.py`, in millimeters:

| ArUco ID | X | Y | Z |
|---:|---:|---:|---:|
| 2 | 299.503 | 199.626 | -2.163 |
| 5 | 182.910 | 202.169 | -11.766 |
| 8 | 321.658 | -254.597 | 7.108 |
| 11 | 215.268 | -261.558 | -8.832 |

These were touched with the `PNEUMATIC` tool, `vertical` variant (the gripper
KARA selects when it connects), with the tip held just above each marker. The
table surface is taken to be `TOUCH_GAP_MM` (2 mm) below them, and a plane is
fitted through the four heights because the table isn't level in robot
coordinates.

Seen from the camera, ID 8 is top-left, 11 top-right, 5 bottom-right and 2
bottom-left, so image-up is robot -Y and image-right is robot -X. The four
points are nearly symmetric, so the camera can't tell this pairing from its
180°-rotated twin, and calibration logs a NOTE when that happens. If the robot
goes to the opposite side of the table, the pairing is rotated: swap the
coordinates of IDs 2 and 11, and of 5 and 8.

### How calibration keeps the map realistic

Calibrating averages the marker corners over 15 frames, then fits the
camera-to-robot mapping in two parts:

- **Shape comes from the camera.** Every marker is a printed square of the
  same size, so the mapping must turn all 16 detected corners into equal
  squares. This fixes perspective, aspect ratio and skew without trusting the
  touched points' accuracy.
- **Placement comes from the robot.** The touched centers only position,
  rotate and scale that shape (least squares), so touch errors average out
  instead of stretching the map. Mirrored maps are rejected.
- **Mixed-up IDs are caught.** All 24 ways of pairing the four IDs with the
  four coordinates are tried. If another pairing fits far better, the log says
  which IDs look swapped and the corrected pairing is used.

The log shows how far the camera puts each marker from its touched point, and
the marker size it measured; compare that with a ruler. If you know the
printed size, set **Marker size** on the Calibrate page for a slightly
better fit. This is the black square only: a 4x4 marker printed with its usual
one-cell white margin is 6/8 of the paper square (2.5 cm paper gives about
19 mm of black).

The camera must stay fixed after calibrating, at the same resolution. The
Calibrate page warns when a marker has moved in the image. To use another
camera or resolution, calibrate again with it.

### Refine with blocks the robot touched

The map can be corrected with blocks measured both ways. For each block,
spread over the board, press **Y** (the camera saves the block's top center as
a `camera` row). Then jog the TCP to that top center and press **C** (a
`robot` row). **Refine mapping** on the Calibrate page pairs each camera row with the
nearest robot row, fits a rotation, scale and shift taking camera XY onto
robot XY, and folds it into `table_calibration.json`. It logs each pair's
error before and after, plus the error on points left out of the fit, and
refuses to save a correction that doesn't help. Only rows taken since the
calibration last changed are used. Calibrating again starts over from the
markers and drops any refinement.

## Drop calibration

Drop calibration measurements are grouped into named profiles on the Cal. Drop
page. **Default** uses the existing `programs/cartesian_coords.csv` unchanged.
Create a profile to start with an empty measurement log; new measurements are
saved to the selected profile automatically. Loading a profile changes both
which points **Plan points** considers complete and which drop correction
Seek uses. The active profile is remembered across restarts. Profiles can be
renamed or deleted from the same page.

The **Cal. Drop** page lets the robot place a block itself. With a block in
the gripper, press **Plan points** (or **M** twice): the points are planned
first, with no motion. Then press **Run** (or **Enter**) to start. Planned
points are only inside the green reach area. Planning chooses each location
by maximizing its distance to the nearest previously measured or planned
location, keeping the three gripper headings at each spot together.

At each point, hold **Q / E** to lower the block to the table, and
**J / L**, **I / K** or **U / O** to turn the gripper. **[ / ]** set the
speed, and **Enter** releases. The arm then homes out of view, measures the
block, logs the camera and release positions with the measured angle, and
moves to the next point without picking the block up. **S** skips a point,
**H** homes, **V / B** open and close the gripper, and **Space** stops. Points
already logged are not repeated, so running again tests new points and a
stopped run carries on where it stopped.

Each successful measurement stores its median raw top-center pixel plus every
accepted camera sample: the top-face outline, fitted box, pixel center, mapped
table position, angle, fit error and confidence. The camera resolution and a
snapshot of the table/camera calibration are stored with the pair. A JPEG crop
around every accepted sample is saved beside the profile log. Archived profiles
retain this observation data for future correction fits and diagnosis.

**Level** sets the stacking height: at level 1 the block is released on one
cube, which you place under the gripper at each point. Two pairs correct
height as a whole, and eight also correct how it varies across the table.

Pairs survive a recalibration. Each calibration stores the pairs with where
its map put the four marker spots, and later maps are lined up with it through
those spots (`drop_pairs.py`). This relies on the markers staying put. If they
have moved more than 5 mm relative to each other, the pairs are skipped with a
warning, and apply again once the markers are back and you recalibrate. If you
move the markers for good, update `MARKER_ROBOT_COORDS_MM` and collect new
pairs.

Raw pixels are kept unchanged when the camera view is unchanged. If a later
calibration detects that the camera moved or resolution changed, saved camera
snapshots are used to project those points into the new view; older pairs
without snapshots fall back to their saved map coordinates.

## Detection

Red, yellow, green and blue blocks are found, each with its angle on the
table, and touching blocks are split apart. Each block is a 3D cube fitted to
its outline (`cube_pose.py`), which gives position, angle and stack level at
once. `FOCAL_PX` and `CUBE_SIDE_MM` there are measured values; change
`CUBE_SIDE_MM` for other blocks. Lens distortion is about 1 px at the image
edges and isn't modeled.

Blocks are only detected inside the border drawn in blue. It runs from the
markers out to the far edge of the reach map, so blocks past the markers are
found too. The thresholds are on the Detection page:

- **Border margin** (30 px): how far outside the border a block's center may sit.
- **Minimum fill** (0.6): regions filling less of their rotated rectangle are ignored.
- **Minimum area** (400 px): smaller regions are noise.

**Confirmation frames** (10, on the Seek/Pick page) is how many frames a block
must be seen in about the same spot before it counts.

The reported XY is the table point under the center of the block's top face.
The visible region is the top face plus its copy shifted down to the bottom
face, so the table point is found without knowing the block's height.
Accuracy depends on the calibration, camera stability, lighting, and blocks
resting on the same plane as the markers.

## Seek and pick up

**Start seek** on the Seek/Pick page (or **X**) watches for blocks of the chosen
colors. When one has been seen steadily for the confirm frames, with a steady
angle, the arm picks it up and lets it go at that color's drop (home, or a
saved pose), then looks for the next block. **End seek gracefully** finishes the
current block and stops; **Space** stops at once. Blocks already visited are skipped until
they are removed, and out-of-reach blocks are skipped too. **Dry run** shows
the plan without moving.

Picking needs at least 6 drop-calibration pairs. The camera-side position is
the measured raw-pixel centroid of the block's top-face outline, saved with the
detector's separate model-fit center and error; the arm-side position is the
actual release pose. Older rows without
pixels are reconstructed from their saved table point, level, and camera model.
The correction maps top-center pixels directly to robot coordinates and reports
leave-one-out prediction error:

- **Position:** a smoothed thin-plate spline maps raw top-center pixels onto
  where the robot actually released the block, absorbing camera and arm error.
- **Height:** the pick height is interpolated from the release heights.
- **Orientation:** the jaws turn to match the block's sides (`plan_pick` in
  `placement.py`). The gripper stays vertical where it can and tilts only as
  needed; a block that can't be reached at its angle is skipped.

For each block the arm moves to the safe height above it, descends straight
down, closes the gripper, lifts, and carries it to the drop.
