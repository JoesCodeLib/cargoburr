#!/usr/bin/env python3
"""
generate_course.py
──────────────────
Generates a Gazebo SDF world file with an orange-cone course.

Usage:
    python3 generate_course.py [output_path]

The generated world is written to:
    output_path  (default: ../worlds/cone_course.sdf)

Course design
─────────────
A varied course with straights, gentle sweeps, and sharp hairpins in both
directions.  Segments are chained automatically — just append ('S', length),
('R', radius, degrees), or ('L', radius, degrees) to the segments list.

Coordinate system
─────────────────
Course runs along the +X axis initially.
Lane centreline starts at (1, 0) to give the vehicle room to start.
"""

import math
import sys
from pathlib import Path

# ── Course parameters ─────────────────────────────────────────────────────────
LANE_HALF_WIDTH = 1.5   # metres from centreline to each cone wall
CONE_SPACING = 1.0      # metres between cones along the centreline
CONE_MODEL = 'orange_cone'

# ── Default output path ──────────────────────────────────────────────────────
SCRIPT_DIR = Path(__file__).parent
DEFAULT_OUT = SCRIPT_DIR.parent / 'worlds' / 'cone_course.sdf'


def generate_straight(start_x: float, start_y: float,
                      heading: float, length: float,
                      spacing: float, half_width: float,
                      ) -> list[tuple[float, float, float, float]]:
    """Generate (left_x, left_y, right_x, right_y) cone pairs along a straight."""
    pairs = []
    dist = 0.0
    perp = heading + math.pi / 2
    perp_x = math.cos(perp)
    perp_y = math.sin(perp)

    while dist <= length:
        cx = start_x + dist * math.cos(heading)
        cy = start_y + dist * math.sin(heading)
        lx = cx + half_width * perp_x
        ly = cy + half_width * perp_y
        rx = cx - half_width * perp_x
        ry = cy - half_width * perp_y
        pairs.append((lx, ly, rx, ry))
        dist += spacing

    return pairs


def generate_arc(centre_x: float, centre_y: float,
                 radius: float, half_width: float,
                 start_angle: float, sweep: float,
                 spacing: float,
                 ) -> list[tuple[float, float, float, float]]:
    """Generate cone pairs along a circular arc.

    start_angle : angle from centre of curvature to the start point (radians)
    sweep       : total arc angle (positive = CCW, negative = CW)
    """
    arc_len = abs(sweep) * radius
    n_steps = max(2, int(arc_len / spacing) + 1)
    angles = [start_angle + sweep * i / (n_steps - 1) for i in range(n_steps)]

    pairs = []
    for angle in angles:
        cx = centre_x + radius * math.cos(angle)
        cy = centre_y + radius * math.sin(angle)
        perp_x = math.cos(angle)   # outward from centre
        perp_y = math.sin(angle)
        if sweep < 0:   # right turn: left = outside
            lx = cx + half_width * perp_x
            ly = cy + half_width * perp_y
            rx = cx - half_width * perp_x
            ry = cy - half_width * perp_y
        else:           # left turn: left = inside
            lx = cx - half_width * perp_x
            ly = cy - half_width * perp_y
            rx = cx + half_width * perp_x
            ry = cy + half_width * perp_y
        pairs.append((lx, ly, rx, ry))

    return pairs


def _arc_geometry(entry_x, entry_y, heading, radius, sweep):
    """Compute arc centre, start_angle, and exit position/heading.

    Returns (cx, cy, start_angle, exit_x, exit_y, exit_heading).
    """
    if sweep < 0:  # right turn — centre is to the RIGHT of travel
        cx = entry_x + radius * math.cos(heading - math.pi / 2)
        cy = entry_y + radius * math.sin(heading - math.pi / 2)
        start_angle = heading + math.pi / 2
    else:           # left turn — centre is to the LEFT of travel
        cx = entry_x + radius * math.cos(heading + math.pi / 2)
        cy = entry_y + radius * math.sin(heading + math.pi / 2)
        start_angle = heading - math.pi / 2

    end_angle = start_angle + sweep
    exit_x = cx + radius * math.cos(end_angle)
    exit_y = cy + radius * math.sin(end_angle)
    exit_heading = (end_angle - math.pi / 2) if sweep < 0 else (end_angle + math.pi / 2)

    return cx, cy, start_angle, exit_x, exit_y, exit_heading


def build_course() -> list[tuple[float, float, float, float]]:
    """Build the full course and return all cone pairs.

    Segment types:
        ('S', length_m)              — straight
        ('R', radius_m, degrees)     — right turn
        ('L', radius_m, degrees)     — left turn
    """
    hw = LANE_HALF_WIDTH
    sp = CONE_SPACING

    segments = [
        ('S', 25.0),              # long opening straight
        ('R', 8.0, 90.0),        # gentle right 90°
        ('S', 18.0),              # medium straight
        ('L', 3.5, 110.0),       # sharp left 110°
        ('S', 10.0),              # short straight
        ('R', 10.0, 60.0),       # wide gentle right 60°
        ('S', 14.0),              # medium straight
        ('R', 3.0, 135.0),       # sharp right 135°
        ('S', 8.0),               # short straight
        ('L', 7.0, 90.0),        # gentle left 90°
        ('S', 20.0),              # long straight
        ('L', 3.5, 90.0),        # sharp left 90°
        ('S', 10.0),              # short straight
        ('R', 5.0, 70.0),        # moderate right 70°
        ('S', 12.0),              # medium straight
        ('L', 12.0, 45.0),       # very gentle left sweep 45°
        ('S', 15.0),              # medium straight
        ('R', 3.0, 90.0),        # sharp right 90°
        ('S', 8.0),               # short straight
        ('L', 5.0, 60.0),        # moderate left 60°
        ('S', 25.0),              # long finish straight
    ]

    all_pairs = []
    x, y = 1.0, 0.0
    hdg = 0.0

    for seg in segments:
        if seg[0] == 'S':
            length = seg[1]
            pairs = generate_straight(x, y, hdg, length, sp, hw)
            all_pairs.extend(pairs)
            x += length * math.cos(hdg)
            y += length * math.sin(hdg)
        else:
            radius, deg = seg[1], seg[2]
            sweep = math.radians(-deg if seg[0] == 'R' else deg)
            cx, cy, sa, ex, ey, ehdg = _arc_geometry(x, y, hdg, radius, sweep)
            pairs = generate_arc(cx, cy, radius, hw, sa, sweep, sp)
            all_pairs.extend(pairs)
            x, y, hdg = ex, ey, ehdg

    return all_pairs


def pairs_to_sdf(pairs: list, vehicle_spawn: tuple = (0.0, 0.0, 0.1)) -> str:
    """Render the course to a complete Gazebo SDF world string."""

    cone_instances = []
    for i, (lx, ly, rx, ry) in enumerate(pairs):
        cone_instances.append(f"""\
    <include>
      <uri>model://{CONE_MODEL}</uri>
      <name>cone_left_{i}</name>
      <pose>{lx:.3f} {ly:.3f} 0 0 0 0</pose>
    </include>""")
        cone_instances.append(f"""\
    <include>
      <uri>model://{CONE_MODEL}</uri>
      <name>cone_right_{i}</name>
      <pose>{rx:.3f} {ry:.3f} 0 0 0 0</pose>
    </include>""")

    cones_block = '\n'.join(cone_instances)
    vx, vy, vz = vehicle_spawn

    return f"""\
<?xml version="1.0" ?>
<!--
  cone_course.sdf — Auto-generated by generate_course.py
  Regenerate with: python3 generate_course.py

  Lane width : {LANE_HALF_WIDTH * 2:.1f} m ({LANE_HALF_WIDTH:.1f} m each side)
  Cones      : {len(pairs) * 2} total ({len(pairs)} pairs)
  Vehicle    : spawned at ({vx}, {vy}, {vz})
-->
<sdf version="1.6">
  <world name="cone_course">

    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system"
            name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system"
            name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system"
            name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system"
            name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <light name="sun" type="directional">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>1 1 1 1</diffuse>
      <specular>0.5 0.5 0.5 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>300 300</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>300 300</size></plane></geometry>
          <material>
            <ambient>0.4 0.4 0.4 1</ambient>
            <diffuse>0.4 0.4 0.4 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

    <model name="start_marker">
      <static>true</static>
      <pose>0.0 0.0 0.01 0 0 0</pose>
      <link name="link">
        <visual name="visual">
          <geometry><box><size>0.5 3.5 0.02</size></box></geometry>
          <material>
            <ambient>0 0.8 0 1</ambient>
            <diffuse>0 0.8 0 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

    <!-- ── Orange cones ──────────────────────────────────────────────────── -->
{cones_block}

  </world>
</sdf>
"""


def main():
    out_path = Path(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT_OUT
    out_path.parent.mkdir(parents=True, exist_ok=True)

    pairs = build_course()
    sdf = pairs_to_sdf(pairs)

    out_path.write_text(sdf)
    print(f'Generated {len(pairs) * 2} cones ({len(pairs)} pairs)')
    print(f'World written to: {out_path}')


if __name__ == '__main__':
    main()
