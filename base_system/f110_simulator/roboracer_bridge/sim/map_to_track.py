"""
Converts 2D PNG tracks into obj files to use them in the Roboracer sim.
"""

import os
import dataclasses
import json
import sys
from pathlib import Path
import shutil

import numpy as np
import yaml
from PIL import Image
from scipy.spatial import cKDTree
from roboracer_sim.tracks.centerline_import import CenterlineImportConfig, write_bundle
from roboracer_sim.tracks.mesh_import import TRACK, FusedTerrain, build_scan_circuit

# next to sim/ in the source tree and in the installed share/roboracer_bridge
TRACK_CONFIG = Path(__file__).resolve().parent.parent / "config" / "track.yaml"
WALL_HEIGHT = yaml.safe_load(TRACK_CONFIG.read_text())["wall_height"]  # [m]

# Get map from argument, default to latest
if len(sys.argv) == 1:
    map_name = 'latest'
else:
    map_name = sys.argv[1]

map_dir = Path(os.environ["MAPS_DIR"]) / map_name
map_yaml = map_dir / f"{map_name}.yaml"
if not map_yaml.is_file():
    sys.exit(f"map {map_name} does not exist in {os.environ['MAPS_DIR']}")
map_metadata = yaml.safe_load(map_yaml.read_text())

res, (ox, oy, _) = map_metadata["resolution"], map_metadata["origin"]

# 2D maps are binarized from the mapping
grey = np.asarray(Image.open(map_dir / map_metadata["image"]).convert("L"))
wall = np.flipud(grey < 128)

terrain = FusedTerrain(
    heights=wall * np.float32(WALL_HEIGHT),
    colors=np.where(wall[..., None], 0.2, 0.6) * np.ones(3),
    scanned=np.ones_like(wall),
    origin=np.array([ox, oy]) + res / 2,  # the sim's cells sit at pixel centres
    cell=res,
    blocked=wall,
)

# The stack's raceline (/global_waypoints) is the sim's reference: errors, progress and laps follow it
wpnts = json.loads((map_dir / "global_waypoints.json").read_text())["global_traj_wpnts_iqp"]["wpnts"]
loop = np.array([[w["x_m"], w["y_m"]] for w in wpnts])
bounds = np.array([[w["d_left"], w["d_right"]] for w in wpnts])

config = CenterlineImportConfig(track_id=map_name, display_name=map_name, scale=1.0, cell_size=res)
circuit = build_scan_circuit(
    terrain, loop, config, half_width=bounds.min(axis=1), drivable_track=True, texture_resolution=0
)

# In the 2D maps, we have a single floor. With the way we have built the track, the sim estimates
# a slope where the walls meet the floor, which is not correct
floor = circuit.heightfield_m < WALL_HEIGHT / 2  # below half a wall is floor
# The sim resamples the line and keeps one symmetric width per point. A raceline sits off-centre,
# so give each resampled point the left/right distances of its nearest raceline point
_, nearest = cKDTree(loop).query(circuit.reference_points[:, :2])
circuit = dataclasses.replace(
    circuit,
    surface_labels=np.where(floor, TRACK, circuit.surface_labels).astype(np.uint8),
    reference_widths=bounds[nearest].astype(np.float32),
)

out = map_dir / "roboracer" / map_name
shutil.rmtree(out, ignore_errors=True)
write_bundle(circuit, config, out, browser_mesh=False)
print(f"wrote {out}")
