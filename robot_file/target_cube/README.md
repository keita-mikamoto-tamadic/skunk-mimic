# ArUco Cube — 1x1x1

![Cube preview](thumbnail.png)

## Parameters

| Parameter | Value |
|-----------|-------|
| Dictionary | `4x4_50` |
| Grid | 1x1x1 (X x Y x Z tags) |
| Box dimensions | 53.33 x 53.33 x 53.33 mm |
| Tag size | 40 mm (6x6 cells) |
| Cell size | 6.667 mm |
| Margin | 1 cell (6.667 mm) |
| Border | 1 cell (6.667 mm) |
| Total tags | 6 |
| Tag IDs | 0–5 |


## Face Layout

| Face | Tag IDs |
|------|---------|
| +X | 0 |
| -X | 1 |
| +Y | 2 |
| -Y | 3 |
| +Z | 4 |
| -Z | 5 |

## Files

| File | Description |
|------|-------------|
| `cube.3mf` | Multi-color 3MF for Bambu Studio |
| `config.json` | Detector config (used by `detect_cube.py`) |
| `thumbnail.png` | 6-view preview |
| `mujoco/cube.xml` | MuJoCo MJCF model |
| `mujoco/cube.obj` | Wavefront OBJ mesh (UV-mapped) |
| `mujoco/cube.mtl` | OBJ material file |
| `mujoco/cube_atlas.png` | Texture atlas |

## Config JSON

```json
{
  "schema_version": 1,
  "target": {
    "type": "cuboid",
    "grid": "1x1x1"
  },
  "dict": "4x4_50",
  "grid": "1x1x1",
  "tag_ids": [
    0,
    1,
    2,
    3,
    4,
    5
  ],
  "faces": {
    "+X": [
      0
    ],
    "-X": [
      1
    ],
    "+Y": [
      2
    ],
    "-Y": [
      3
    ],
    "+Z": [
      4
    ],
    "-Z": [
      5
    ]
  },
  "tag_size_mm": 40.0,
  "cell_size_mm": 6.666666666666667,
  "margin_cells": 1,
  "border_cells": 1,
  "marker_pixels": 6,
  "box_dims": [
    53.333333333333336,
    53.333333333333336,
    53.333333333333336
  ]
}
```

## Regenerate

```bash
aprilcube generate --grid 1x1x1 --dict 4x4_50 --tag-size 40 --margin-cell 1 --border-cell 1 -o target_cube
```
