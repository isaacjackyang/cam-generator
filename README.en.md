# Cam Generator cam-gen

[繁體中文](README.md) · [English](README.en.md) · [日本語](README.ja.md) · [한국어](README.ko.md)

> The program's interface is in Traditional Chinese. This page gives the on-screen Chinese label in parentheses where you need it.

A cam generator written in native Rust that supports ten kinds of cams: plate, constant-breadth and constant-diameter, conjugate, groove, linear, cylindrical, end, conical, spherical and indexing cams. In a window with illustrated diagrams, set the follower motion segment by segment, draw the displacement diagram directly, or import a CSV curve. The program determines the dimensions and calculates pressure angle, curvature, contact stress and torque.

It outputs **STEP** (solids with exact surfaces for CAD), **STL** (3D printing), **DXF** (profile drawings), **G-code** (milling) or **CSV** (coordinate tables). Dimension drawings, charts and results can be exported as **PDF**, **PNG**, **SVG** or **CSV**. The same program is also an MCP server that AI agents can use directly, and it has a command line.

![Main window](docs/images/gui.png)

| Plate: translating roller | Plate: oscillating roller | Plate: translating flat face | Plate: oscillating flat face |
|:---:|:---:|:---:|:---:|
| ![Plate cam](docs/images/plate_roller.png) | ![Oscillating follower](docs/images/plate_arm.png) | ![Flat-faced follower](docs/images/plate_flat.png) | ![Oscillating flat-faced follower](docs/images/plate_arm_flat.png) |

| Plate: knife edge | Plate: hand-drawn diagram | Constant breadth | Constant diameter |
|:---:|:---:|:---:|:---:|
| ![Knife-edge follower](docs/images/plate_knife.png) | ![Cam from a hand-drawn displacement diagram](docs/images/diagram.png) | ![Constant-breadth cam](docs/images/constant_breadth.png) | ![Constant-diameter cam](docs/images/constant_diameter.png) |

| Conjugate: translating frame | Conjugate: oscillating double arm | Groove: translating | Groove: oscillating |
|:---:|:---:|:---:|:---:|
| ![Conjugate cam](docs/images/conjugate.png) | ![Conjugate cam with double arm](docs/images/conjugate_arm.png) | ![Groove cam](docs/images/groove.png) | ![Groove cam with oscillating follower](docs/images/groove_arm.png) |

| Linear | End | Cylindrical: translating | Cylindrical: oscillating |
|:---:|:---:|:---:|:---:|
| ![Linear cam](docs/images/linear.png) | ![End cam](docs/images/end.png) | ![Cylindrical cam](docs/images/barrel.png) | ![Cylindrical cam with oscillating follower](docs/images/barrel_arm.png) |

| Conical | Spherical | Indexing: cylindrical | Indexing: globoidal |
|:---:|:---:|:---:|:---:|
| ![Conical cam](docs/images/cone.png) | ![Spherical cam](docs/images/sphere.png) | ![Cylindrical indexing cam](docs/images/index_cylindrical.png) | ![Globoidal indexing cam](docs/images/index_globoidal.png) |

| Conjugate groove: stepped groove | Conjugate groove: clamped ridge | Conjugate cylindrical: stepped groove | Conjugate cylindrical: clamped ridge |
|:---:|:---:|:---:|:---:|
| ![Stepped groove](docs/images/groove_conjugate.png) | ![Clamped ridge](docs/images/groove_ridge.png) | ![Stepped groove on a cylinder](docs/images/barrel_conjugate.png) | ![Clamped ridge on a cylinder](docs/images/barrel_ridge.png) |

## Supported types

| Cam | JSON name | Follower | How contact is kept |
|---|---|---|---|
| Plate | `plate` | Roller, flat face or knife edge; translating or oscillating | Spring or gravity |
| Constant breadth, constant diameter | `constant` | Translating frame with two flat faces (constant breadth) or two rollers (constant diameter) | One cam touches both sides of the frame at once |
| Conjugate | `conjugate` | Two rollers on a translating frame or an oscillating double arm | Two cam plates clamp from both sides |
| Groove | `groove` | Roller in a groove on the face of a disc; translating or oscillating | Both sides of the groove; conjugate form available |
| Linear | `linear` | Roller or knife edge, translating; the cam is a plate that slides left and right | Spring or gravity |
| Cylindrical | `barrel` | Roller in a groove, translating along the axis or mounted on a swing arm | Both sides of the groove; conjugate form available |
| End | `end` | Roller pushed by the end face of a cylinder, translating along the axis or mounted on a swing arm | Spring or gravity |
| Conical | `cone` | Roller in a groove, translating along a generatrix of the cone | Both sides of the groove; conjugate form available |
| Spherical | `sphere` | Roller in a groove; the swing arm turns about an axis through the sphere center | Both sides of the groove; conjugate form available |
| Indexing | `index` | Turret with 4 ~ 60 stations; cylindrical or globoidal | A ridge held between two rollers |

Motion is set differently for three of them:

- **Constant breadth and constant diameter**: set only the first half turn (180°), starting at 0 and ending at the highest position. The second half follows from the first and is generated automatically.
- **Linear cam**: 360° represents the full sliding length of the cam plate. Motion starts at 0 and can end at any height.
- **Indexing cam**: motion starts at 0, can only move forward, and ends at one station (360° divided by the number of stations). The turret advances one station per cam revolution, and the ridge locks it during dwells.

Not available at present: parallel-shaft indexing cams, conical cams with oscillating followers, and linear cams with flat-faced followers (a flat face would simply rest on the highest point).

### Conjugate forms of groove cams

Groove, cylindrical, conical and spherical cams all have conjugate forms. An ordinary groove must be slightly wider than the roller, so there is backlash when the roller changes sides, and the roller slips as its direction of rotation suddenly reverses. The conjugate form uses two rollers, each against one side, in one of two constructions:

**Stepped groove** (階梯溝槽): two independently rotating rollers on the same shaft.

- The large roller A is in the upper layer near the opening and touches only the side that pushes the follower away from its lowest position. The small roller B is in the lower layer and touches only the other side.
- In each layer, the side without contact has extra relief. The lower layer is narrower than the upper one, so it can be machined directly from the opening with no undercut.

**Clamped ridge** (凸脊夾持): the cam carries a ridge, and two identical rollers clamp it from both sides.

- Both rollers are the same size and have their own shafts, so bearings are easy to arrange, and both sides of the ridge are easy to machine and measure.
- The thickness of the ridge varies with its slope, and the program warns you when it is too thin. Increasing the "roller center distance" (滾子中心距) makes it thicker.

In the conjugate forms, "groove clearance" (溝槽間隙) or "roller clearance" (滾子間隙) is the total for both rollers and defaults to 0. In actual assembly, preload is usually fine-tuned with an eccentric pin.

## Settings

| Item | Contents |
|---|---|
| Motion | Any number of segments, each with an angle, end position and motion curve; a segment whose end position equals the previous one is a dwell. The total must be 360° (180° for constant breadth and constant diameter) and the lowest position is 0. You can also use a hand-drawn displacement diagram or import CSV |
| Motion curve | Cycloidal, modified sine, modified trapezoid, 3-4-5 polynomial, 4-5-6-7 polynomial, simple harmonic, constant acceleration and deceleration, modified constant velocity |
| Rotation | Clockwise or counterclockwise (seen from the front), speed, target pressure angle |
| Follower | Roller diameter and width, offset, arm length, pivot distance and position, center distance or angle between two rollers, small roller diameter, number of stations and turret radius |
| Body | Base circle diameter, thickness, outside diameter, body length, cone angle, groove depth or ridge height, clearance, spacing of the two conjugate plates, full travel and bottom height of a linear cam |
| Bore | Round, keyed (keyway per DIN 6885 / JIS B 1301 or custom), square or hexagonal, with adjustable orientation |
| Material and loads | Cam and roller materials, mass of the moving parts, constant load, spring rate and preload, allowable contact stress |
| Machining | Tool diameter, feed, spindle speed, depth per pass, safe height (G-code only) |
| Other | Front and rear hubs; number, diameter and pitch circle of screw holes. Linear cams have no bore or hubs; cylindrical, conical, spherical and indexing cams have no screw holes |

The program determines any dimension marked "automatic" (自動). For the base circle, outside diameter or full travel, it chooses the smallest value allowed by the pressure angle, curvature and bore, and enlarges it further when the motion is so winding that the roller would cut into another part of the cam. If a design cannot be made, for example because the profile would be undercut, the roller does not fit or the bore meets the profile, the program explains why and lists the allowed values.

### Choosing a motion curve

| Curve | JSON name | Suitable for |
|---|---|---|
| Cycloidal | `cycloidal` | High speed (default) |
| Modified sine | `modified_sine` | Heavy loads, with lower velocity and torque |
| Modified trapezoid | `modified_trapezoid` | Lower maximum acceleration |
| 3-4-5 polynomial | `poly_345` | General high speed |
| 4-5-6-7 polynomial | `poly_4567` | Very high speed; jerk is also continuous |
| Simple harmonic | `harmonic` | Medium speed; acceleration jumps where it meets a dwell |
| Constant acceleration and deceleration | `parabolic` | Low speed |
| Modified constant velocity | `constant_velocity` | Constant velocity in the middle half, smooth start and stop at the ends |

A pure constant-velocity curve is not offered: its velocity jumps at the start and end, causing severe shock.

### Hand-drawn displacement diagram

![Hand-drawn displacement diagram](docs/images/diagram_editor.png)

Every kind of cam and follower can be designed with a hand-drawn displacement diagram, and your drawing is kept when you switch types. Under "Motion" (運動), choose "Hand-drawn diagram" (手繪位置圖). The diagram appears below the 3D preview, with cam angle on the horizontal axis and position on the vertical axis (angle for an oscillating follower):

- **Edit points**: drag a point to move it, double-click an empty area to add one, and right-click a point, or select it and press Delete, to remove it. Exact numbers can be entered in the table on the left.
- **Draw freehand**: hold the left button and draw. Releasing it replaces that part of the curve. The line is smoothed automatically and reduced to a few points that you can edit further. If an end is within 12° of an existing point, it joins that point smoothly.
- You can undo and redo, snap to the grid, and enlarge the diagram to fill the whole center area.

The line from each point to the next can be chosen separately:

| Line | JSON name | Description |
|---|---|---|
| Straight | `straight` | Constant velocity; a dwell if both points are at the same height |
| Smooth curve | `curve` | A curve through the points; adjacent curves join into one |
| Motion curve | `law` | From rest to rest, using any curve in the table above |

Corners where different lines meet are rounded automatically, so velocity and acceleration are both continuous. **Rounding does not change the positions you set**: the curve passes exactly through every point, dwells keep their full length, and the highest and lowest positions stay the same. Speeding up and slowing down happens on the lines within the "corner rounding" (轉折圓滑) angle beside each corner, so the middle of a straight line runs slightly faster than before. In the diagram, the dashed line is the original and orange marks the rounded range. Each corner can have its own angle, which is reduced automatically when a segment is too short.

With simple harmonic or constant acceleration and deceleration, the acceleration jumps inside the curve remain; only the two ends are rounded.

### Importing a motion curve

"Import CSV…" (匯入 CSV…) turns curves calculated by other software, or measured data, into a displacement diagram. The file can be CSV or text, separated by commas, semicolons, tabs or spaces:

- One column of angles and one of positions. Angles are in degrees, or in radians if the column name contains `rad`.
- A single column of positions is treated as evenly spaced over one revolution.
- The "motion and profile CSV" (運動與輪廓 CSV) written by this program can also be imported again.

The program represents the curve with a small number of points and shows the maximum difference from the original data. You can keep editing the imported curve in the diagram.

### Load calculation

From speed, mass, load and spring, the program calculates contact force, contact stress (Hertzian) and driving torque at every angle and shows them on the "Loads" (受力) tab of "Curves" (曲線). For a linear cam it shows the pushing force.

- For cams that rely on a spring, leave the spring rate and preload at 0 and the program calculates what is needed to keep the follower from lifting off. It warns you if the spring you enter is too weak.
- It also warns when contact stress exceeds the allowable value. The allowable value is a typical figure for the weaker material, or you can enter your own.
- Friction, bearing losses and elastic deformation are not included. A knife-edge follower has no contact stress because its tip radius is unknown. These figures are suitable for comparing designs and preliminary selection and cannot replace formal strength verification.

## Building

Requires [Rust](https://rustup.rs) 1.94 or later. On Windows, the C++ tools from Visual Studio Build Tools are also required.

```powershell
cargo build --release
```

This produces two executables in `target\release`. They have the same contents, and each can be copied elsewhere and used on its own:

| File | Purpose |
|---|---|
| `cam-gen-gui.exe` | Double-click to open the window, without a console; can also serve as the MCP server |
| `cam-gen.exe` | Command line in a terminal; also opens the window when run without arguments |

## Using the window

1. Choose the cam type.
2. Set up the follower. For cams with a groove, choose a single roller or conjugate double rollers under "Form" (型式), then choose stepped groove or clamped ridge.
3. Set each motion segment, pick a set from "Common motions" (常用運動), switch to "Hand-drawn diagram" (手繪位置圖), or import CSV.
4. Set the cam body, bore, hubs and screw holes.
5. If you need load calculations, set materials, mass, loads and spring.
6. Choose an output format and click "Export" (匯出). For STEP and STL, check "Include follower" (含從動件) to export the follower as well. For PDF, PNG and SVG, check the contents to include. For G-code, set the tool and feed.

When the mouse is over a field on the left, the diagram at the upper right marks the corresponding dimension. In the 3D preview, use the left button to rotate, the right button to pan, the wheel to zoom and a double-click to reset. "Play" (播放) shows the cam turning. Click or drag on the curves at the right to turn the cam to that angle.

The JSON files used by "Save parameters" (儲存參數) and "Open parameters" (開啟參數) have the same format as those used by the command line and AI agents.

## Output files

| Format | Contents |
|---|---|
| STEP | AP214 solid in mm; an assembly when the follower is included |
| STL | Binary mesh with adjustable accuracy |
| DXF | 1:1 profile. Layer `PROFILE` is the profile and `PITCH_CURVE` the path of the roller center; the second conjugate plate or the lower layer of a groove is in `PROFILE_B`. Cylindrical, end and indexing cams are developments of the outer surface; conical cams unroll into a sector; spherical and globoidal surfaces cannot be flattened, so the drawing shows angle horizontally and length along the surface vertically |
| G-code | Milling program (`.nc`), see the next section |
| Motion and profile CSV | Position, velocity, acceleration, jerk, pressure angle, radius of curvature, loads and profile coordinates at every 1° |
| Results CSV | Calculated dimensions, maximum pressure angle, minimum radius of curvature, maximum velocity and acceleration, loads, volume, weight, warnings and notes; one item per row, with values and units in separate columns |
| PDF | Dimension drawing, charts and results on A4; text can be selected and searched |
| PNG, SVG | Same contents as the PDF, with height adjusted to fit. PNG is a 192 dpi image; SVG is a vector drawing |

![Charts and results](docs/images/page.png)

The contents of PDF, PNG and SVG files can be chosen item by item: the dimension drawing; charts of position, velocity, acceleration, jerk, pressure angle, contact force and torque; and the results.

The follower is a simplified schematic model (roller, pin, rod or arm) for checking layout and interference. It does not include bearings, guides or fasteners.

### G-code

The program uses ordinary `G0`, `G1`, `G2` and `G3` in mm. Tool radius is already included, so no compensation is needed on the machine. Comments at the beginning give the tool, origin, stock and estimated time.

| Cam | Machine | Method |
|---|---|---|
| Plate, constant breadth and constant diameter, conjugate, groove, linear | 3-axis | Milled in layers along the profile. The workpiece must be flipped for the second conjugate plate |
| Cylindrical, end, cylindrical indexing | 4-axis (the A axis turns the cam) | The tool follows the roller's path while the A axis turns |
| Conical | 4-axis with the spindle or table tilted at a fixed angle (B) | Same as above |
| Spherical, globoidal indexing | 5-axis (A and B move simultaneously) | Same as above; coordinates are tool tip positions and need the machine's tool center point control |

- With a tool diameter of 0, a common size that fits is chosen automatically. For grooves, a tool about as wide as the groove is best. With a smaller tool, the two walls are milled separately. This does not overcut, but leaves a little extra material at the upper and lower edges (within 0.03 mm at the example dimensions, up to 0.08 mm for a globoidal indexing cam).
- 4-axis and 5-axis programs use inverse-time feed (`G93`), which the machine must support.
- The stock shape, keyways and the corners of square and hexagonal bores must be machined separately; the comments remind you.
- **Check the program in simulation software before running it**, and confirm that the positive direction of the A axis matches your machine. If it is reversed, the cam will be mirrored.

## Command line

```powershell
.\target\release\cam-gen.exe example groove_conjugate | Out-File cam.json -Encoding utf8
```

```powershell
.\target\release\cam-gen.exe info --spec cam.json
```

```powershell
.\target\release\cam-gen.exe generate --spec cam.json --out cam.step --follower
```

Charts and results. Use `--show` to choose the contents, or omit it to include everything:

```powershell
.\target\release\cam-gen.exe generate --spec cam.json --out charts.pdf --show position,acceleration,results
```

```powershell
.\target\release\cam-gen.exe generate --spec cam.json --out results.csv --format results
```

Put a motion curve from CSV into a parameter file:

```powershell
.\target\release\cam-gen.exe import --motion curve.csv --spec cam.json --out cam2.json
```

G-code:

```powershell
.\target\release\cam-gen.exe generate --spec cam.json --out cam.nc
```

3D preview image:

```powershell
.\target\release\cam-gen.exe render --spec cam.json --out cam.png --angle 90
```

`--show` accepts `drawing`, `position`, `velocity`, `acceleration`, `jerk`, `pressure_angle`, `force`, `torque` and `results`.

Example names: `plate_roller`, `plate_arm`, `plate_flat`, `plate_arm_flat`, `plate_knife`, `constant_breadth`, `constant_diameter`, `conjugate`, `conjugate_arm`, `groove`, `groove_arm`, `groove_conjugate`, `groove_ridge`, `linear`, `barrel`, `barrel_arm`, `barrel_conjugate`, `barrel_ridge`, `end`, `cone`, `sphere`, `index_cylindrical`, `index_globoidal`, `diagram`. `table` lists the values at each angle, `schema` prints the full parameter format, and every command accepts `--help`.

## Parameter format

You only need to write fields that differ from the defaults. Misspelled field names are rejected. Lengths are in mm and angles in degrees; a dimension of `0` means automatic.

```json
{
  "cam": "barrel",
  "motion": {
    "segments": [
      { "angle": 120, "to": 30, "law": "modified_sine" },
      { "angle": 60, "to": 30 },
      { "angle": 120, "to": 0, "law": "modified_sine" },
      { "angle": 60, "to": 0 }
    ],
    "direction": "ccw",
    "rpm": 60
  },
  "follower": { "roller_diameter": 16, "second_roller_diameter": 0 },
  "body": { "conjugate": true, "clearance": 0 }
}
```

The names for `cam` are listed under "Supported types". `body.conjugate` only affects `groove`, `barrel`, `cone` and `sphere`, and `body.conjugate_form` selects the construction: `stepped` (stepped groove, default) or `ridge` (clamped ridge). Positions are in degrees for oscillating followers (`"movement": "oscillating"`), spherical cams and indexing cams. For an indexing cam, `body.stations` is the number of stations, `body.index_form` the shape (`cylindrical` or `globoidal`) and `follower.arm_length` the turret radius. Materials and loads are in `load`, and machining parameters in `machining`.

To use a displacement diagram, set `motion.source` to `diagram`. `segments` is then ignored:

```json
{
  "motion": {
    "source": "diagram",
    "diagram": {
      "rounding": 15,
      "points": [
        { "angle": 0, "position": 0 },
        { "angle": 60, "position": 0, "line": "straight" },
        { "angle": 150, "position": 12, "line": "curve" },
        { "angle": 220, "position": 8, "line": "law", "law": "cycloidal", "rounding": 10 }
      ]
    }
  }
}
```

Point angles run in ascending order from 0 to less than 360, and the line of the last point connects back to the first. For constant-breadth and constant-diameter cams, points go only up to 180°. Linear and indexing cams stay in place after the last point.

## For AI agents

Run the executable with `mcp` to start an MCP server over standard input and output. For Claude Code, for example, run this in the project folder:

```powershell
claude mcp add cam-gen -- "$PWD\target\release\cam-gen-gui.exe" mcp
```

The tools are `cam_example`, `cam_calculate`, `cam_table`, `cam_render`, `cam_generate`, `cam_import_motion`, `cam_load_spec` and `cam_save_spec`. Setup instructions are also available under "AI agent…" at the upper right of the window.

## Geometry

- Coordinates: the cam axis is the Z axis and the front faces +Z. At a cam angle of 0°, the follower is on the +Y side (as is the roller of an oscillating follower).
- The profile of plate, conjugate and groove cams is the path of the roller center offset along its normal by the roller radius; for flat-faced followers it is calculated as an envelope. Profiles are represented as B-splines, and dwells are true arcs.
- The walls of cylindrical, end, conical, spherical and indexing cams are envelopes swept by the cylindrical roller. They touch the roller at every depth and are not an approximation made by rolling up a flat development.
- Every segment of a hand-drawn displacement diagram is a polynomial or motion curve in the angle and is used directly to calculate the profile, not sampled and approximated.
- A linear cam slides along X: to the left when set to counterclockwise, to the right when clockwise.
- The second plate of a conjugate cam is derived from the motion of the first, so the two rollers keep a fixed center distance or angle at every cam angle.

## Tests

```powershell
cargo test --release
```

The tests cover motion curves, hand-drawn displacement diagrams (3000 sets of random diagrams all pass exactly through their set points), profiles, whether solids are closed, volume, file formats, layout of the chart pages (no overlapping text, nothing outside the paper), loads, G-code (the path cut by the tool must match the profile) and window operation. They also run 34 combinations of cam and follower, each with 6 displacement diagrams and both directions of rotation, plus 600 sets of random parameters: every cam that can be generated must be a closed solid, and the roller must not cut into the cam.
