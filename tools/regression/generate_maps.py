#!/usr/bin/env python3
"""Generate paired Gazebo .world and Nav2 .pgm/.yaml maps with exact geometry match."""

from dataclasses import dataclass
import math
from pathlib import Path
from typing import List, Tuple


@dataclass
class Box:
    name: str
    x: float
    y: float
    sx: float
    sy: float
    height: float = 1.8
    yaw: float = 0.0
    color: str = "0.52 0.56 0.62 1"


@dataclass
class MapSpec:
    name: str
    width: float
    height: float
    wall_t: float
    resolution: float
    obstacles: List[Box]


def build_outer_walls(w: float, h: float, t: float) -> List[Box]:
    return [
        Box("wall_north", 0.0, h / 2.0 + t / 2.0, w + 2.0 * t, t, 2.0, 0.0, "0.38 0.40 0.44 1"),
        Box("wall_south", 0.0, -(h / 2.0 + t / 2.0), w + 2.0 * t, t, 2.0, 0.0, "0.38 0.40 0.44 1"),
        Box("wall_west", -(w / 2.0 + t / 2.0), 0.0, t, h, 2.0, 0.0, "0.38 0.40 0.44 1"),
        Box("wall_east", (w / 2.0 + t / 2.0), 0.0, t, h, 2.0, 0.0, "0.38 0.40 0.44 1"),
    ]


MAP_SPECS: List[MapSpec] = [
    # 10x8 m 双折 S 弯窄巷：两处 1.80 m 通道（车宽 0.42 m，留足余量验证 BT/FTG/PP 泛化）
    MapSpec(
        name="warehouse_slalom_1p8m",
        width=10.0,
        height=8.0,
        wall_t=0.20,
        resolution=0.05,
        obstacles=[
            Box("baffle_west", -1.50, 0.90, 0.60, 6.20, 1.80),   # 南侧留口 y in [-4.00, -2.20] = 1.80 m
            Box("baffle_east", 1.50, -0.90, 0.60, 6.20, 1.80),   # 北侧留口 y in [+2.20, +4.00] = 1.80 m
        ],
    ),
    # 10x8 m 门洞瓶颈：1.40 m 中央门洞 + 西侧导流块
    MapSpec(
        name="warehouse_choke_1p4m",
        width=10.0,
        height=8.0,
        wall_t=0.20,
        resolution=0.05,
        obstacles=[
            Box("pillar_north", 0.0, 2.35, 0.80, 3.30, 1.80),    # y in [0.70, 4.00]
            Box("pillar_south", 0.0, -2.35, 0.80, 3.30, 1.80),   # y in [-4.00, -0.70] -> 门洞 1.40 m
            Box("deflector_w", -2.40, -0.80, 0.80, 1.40, 1.60),  # 迫使斜向入洞
        ],
    ),
]


def point_in_box(px: float, py: float, b: Box) -> bool:
    dx = px - b.x
    dy = py - b.y
    c = math.cos(-b.yaw)
    s = math.sin(-b.yaw)
    lx = dx * c - dy * s
    ly = dx * s + dy * c
    return abs(lx) <= b.sx / 2.0 + 1e-9 and abs(ly) <= b.sy / 2.0 + 1e-9


def render_world(spec: MapSpec, all_boxes: List[Box]) -> str:
    models = []
    for b in all_boxes:
        models.append(f"""
    <model name="{b.name}">
      <static>true</static>
      <pose>{b.x:.4f} {b.y:.4f} {b.height / 2.0:.4f} 0 0 {b.yaw:.6f}</pose>
      <link name="link">
        <collision name="c">
          <geometry><box><size>{b.sx:.4f} {b.sy:.4f} {b.height:.4f}</size></box></geometry>
        </collision>
        <visual name="v">
          <geometry><box><size>{b.sx:.4f} {b.sy:.4f} {b.height:.4f}</size></box></geometry>
          <material>
            <ambient>{b.color}</ambient>
            <diffuse>{b.color}</diffuse>
          </material>
        </visual>
      </link>
    </model>""")

    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <world name="{spec.name}">
    <physics type="ode">
      <real_time_update_rate>1000</real_time_update_rate>
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1</real_time_factor>
    </physics>
    <plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">
      <ros>
        <namespace>/gazebo</namespace>
      </ros>
      <update_rate>20.0</update_rate>
    </plugin>
    <include><uri>model://sun</uri></include>
    <include><uri>model://ground_plane</uri></include>
{''.join(models)}
  </world>
</sdf>
"""


def render_pgm_and_yaml(spec: MapSpec, all_boxes: List[Box]) -> Tuple[bytes, str]:
    origin_x = -(spec.width / 2.0 + spec.wall_t)
    origin_y = -(spec.height / 2.0 + spec.wall_t)
    total_w = spec.width + 2.0 * spec.wall_t
    total_h = spec.height + 2.0 * spec.wall_t
    res = spec.resolution
    cols = int(round(total_w / res))
    rows = int(round(total_h / res))

    buf = bytearray(cols * rows)
    for row in range(rows):
        wy = origin_y + (rows - 1 - row + 0.5) * res
        base = row * cols
        for col in range(cols):
            wx = origin_x + (col + 0.5) * res
            occupied = any(point_in_box(wx, wy, b) for b in all_boxes)
            buf[base + col] = 0 if occupied else 254

    header = f"P5\n{cols} {rows}\n255\n".encode("ascii")
    yaml_text = (
        f"image: {spec.name}.pgm\n"
        f"mode: trinary\n"
        f"resolution: {res}\n"
        f"origin: [{origin_x:.4f}, {origin_y:.4f}, 0]\n"
        f"negate: 0\n"
        f"occupied_thresh: 0.65\n"
        f"free_thresh: 0.25\n"
    )
    return header + bytes(buf), yaml_text


def main() -> None:
    out_dir = Path(__file__).resolve().parent / "maps"
    out_dir.mkdir(parents=True, exist_ok=True)
    for spec in MAP_SPECS:
        all_boxes = build_outer_walls(spec.width, spec.height, spec.wall_t) + spec.obstacles
        (out_dir / f"{spec.name}.world").write_text(render_world(spec, all_boxes), encoding="utf-8")
        pgm_bytes, yaml_text = render_pgm_and_yaml(spec, all_boxes)
        (out_dir / f"{spec.name}.pgm").write_bytes(pgm_bytes)
        (out_dir / f"{spec.name}.yaml").write_text(yaml_text, encoding="utf-8")
        print(f"[generate_maps] generated {spec.name} -> {out_dir}")


if __name__ == "__main__":
    main()


