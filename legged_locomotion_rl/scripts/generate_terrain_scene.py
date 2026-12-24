#!/usr/bin/env python3
# Copyright (c) 2025, Bartłomiej Krajewski
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.

# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.

# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <http://www.gnu.org/licenses/>.

# Authors: Bartłomiej Krajewski (https://github.com/BartlomiejK2)

"""
Generates a MuJoCo training scene (MJCF) with a grid of terrain tiles: rows are terrain kinds, columns are levels
of difficulty. Kinds:
 - stairs_up: pyramid of steps, the robot starts on its top platform (it walks down first),
 - stairs_down: pit of steps sunk into the plaza, the robot starts on its bottom platform (it walks up first),
 - rubble: flat topped stones of random sizes and heights around a flat platform.
Level 0 of every kind is flat. Every tile has a flat platform in its center with a start place
(site start_<kind>_<level>). Tiles are separated by flat walkways of the plaza.

The scene follows the rules of MujocoScene: terrain geoms are in the world body and in group 2, robot geoms (the
included robot file) are not, terrain is seen from above (no overhangs). The plaza is a slab of boxes with its top
at z = 0, pits are holes in it, the infinite ground plane is at the bottom of the slab.

Every size is an argument, so the scene fits other robots (step heights, platform for the robot footprint).

Example:
  python3 generate_terrain_scene.py --robot meldog.xml --output ../config/mujoco/terrain_grid.xml
"""

import argparse
import math
import os
import random


def parse_list(text):
    return [float(value) for value in text.split(",") if value.strip()]


def box(name, center, half_sizes, rgba):
    """Box geom of the terrain class"""
    return ('    <geom name="{}" class="terrain" type="box" pos="{:.4f} {:.4f} {:.4f}" size="{:.4f} {:.4f} {:.4f}" '
            'rgba="{}"/>').format(name, center[0], center[1], center[2], half_sizes[0], half_sizes[1],
                                  half_sizes[2], rgba)


def column(name, x, y, half_x, half_y, bottom, top, rgba):
    """Box from the bottom to the top height (vertical prism with a rectangular base)"""
    return box(name, (x, y, 0.5 * (bottom + top)), (half_x, half_y, 0.5 * (top - bottom)), rgba)


def frame(name, x, y, inner, outer, bottom, top, rgba):
    """Square frame (4 boxes) between inner and outer half sizes around (x, y)"""
    middle = 0.5 * (inner + outer)
    width = 0.5 * (outer - inner)
    return [
        column(name + "_front", x + middle, y, width, inner, bottom, top, rgba),
        column(name + "_back", x - middle, y, width, inner, bottom, top, rgba),
        column(name + "_left", x, y + middle, outer, width, bottom, top, rgba),
        column(name + "_right", x, y - middle, outer, width, bottom, top, rgba),
    ]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--robot", default="meldog.xml",
                        help="robot MJCF file included by the scene (path relative to the output file)")
    parser.add_argument("--output", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config",
                                                         "mujoco", "terrain_grid.xml"),
                        help="output MJCF file")
    parser.add_argument("--tile-size", type=float, default=6.0, help="side of a tile with its walkway [m]")
    parser.add_argument("--border", type=float, default=3.0, help="flat plaza around all tiles [m]")
    parser.add_argument("--platform-size", type=float, default=1.6,
                        help="side of the flat platform in the center of every tile, start place of the robot [m]")
    parser.add_argument("--steps", type=int, default=6, help="height changes of pyramids and pits")
    parser.add_argument("--step-depth", type=float, default=0.3, help="depth (tread) of a step [m]")
    parser.add_argument("--step-heights", type=parse_list, default=parse_list("0.0,0.03,0.06,0.09,0.12"),
                        help="step height of every level [m], 0.0: flat")
    parser.add_argument("--stone-heights", type=parse_list, default=parse_list("0.0,0.02,0.04,0.06,0.08"),
                        help="maximum stone height of every level [m], 0.0: flat")
    parser.add_argument("--rubble-size", type=float, default=5.0, help="side of a rubble field [m]")
    parser.add_argument("--stone-cell", type=float, default=0.4, help="side of a cell with one stone [m]")
    parser.add_argument("--minimum-stone-size", type=float, default=0.2, help="minimum side of a stone [m]")
    parser.add_argument("--minimum-stone-height-factor", type=float, default=0.25,
                        help="minimum stone height as a factor of the maximum one")
    parser.add_argument("--seed", type=int, default=0, help="seed of stone sizes, positions and heights")
    arguments = parser.parse_args()

    if len(arguments.step_heights) != len(arguments.stone_heights):
        parser.error("step heights and stone heights need the same number of levels")
    feature = arguments.platform_size + 2.0 * (arguments.steps - 1) * arguments.step_depth
    if feature > arguments.tile_size:
        parser.error("pyramids and pits ({:.2f} m) do not fit into tiles".format(feature))
    if not arguments.platform_size < arguments.rubble_size <= arguments.tile_size:
        parser.error("rubble fields have to be larger than the platform and fit into tiles")
    if not 0.0 < arguments.minimum_stone_size <= arguments.stone_cell:
        parser.error("minimum stone size has to be positive and not greater than the stone cell")

    generator = random.Random(arguments.seed)
    levels = len(arguments.step_heights)
    kinds = ["stairs_up", "stairs_down", "rubble"]
    tile = arguments.tile_size
    half_tile = 0.5 * tile
    platform = 0.5 * arguments.platform_size
    # Half size of pyramids and pits
    feature_half = 0.5 * feature

    # Plaza slab is thicker than the deepest pit
    depth = max(arguments.step_heights) * arguments.steps
    bottom = -(depth + 0.1)

    plaza_rgba = "0.72 0.74 0.76 1"
    stairs_rgba = "0.55 0.6 0.68 1"
    pit_rgba = "0.45 0.5 0.6 1"
    stone_rgba = "0.4 0.42 0.45 1"

    geoms = []
    sites = []
    width = levels * tile
    height = len(kinds) * tile
    for row, kind in enumerate(kinds):
        for level in range(levels):
            x = (level - 0.5 * (levels - 1)) * tile
            y = (0.5 * (len(kinds) - 1) - row) * tile
            name = "{}_{}".format(kind, level)
            step = arguments.step_heights[level]
            stone = arguments.stone_heights[level]
            start_height = 0.0

            if kind == "stairs_down" and step > 0.0:
                # Plaza around the pit, rings of steps down, bottom platform
                geoms += frame(name + "_plaza", x, y, feature_half, half_tile, bottom, 0.0, plaza_rgba)
                for k in range(1, arguments.steps):
                    outer = feature_half - (k - 1) * arguments.step_depth
                    geoms += frame("{}_step_{}".format(name, k), x, y, outer - arguments.step_depth, outer, bottom,
                                   -k * step, pit_rgba)
                start_height = -arguments.steps * step
                geoms.append(column(name + "_platform", x, y, platform, platform, bottom, start_height, pit_rgba))
                sites.append((name, x, y, start_height))
                continue

            geoms.append(column(name + "_plaza", x, y, half_tile, half_tile, bottom, 0.0, plaza_rgba))

            if kind == "stairs_up" and step > 0.0:
                # Stacked boxes, the top one is the platform
                for k in range(1, arguments.steps + 1):
                    half = feature_half - (k - 1) * arguments.step_depth
                    geoms.append(column("{}_step_{}".format(name, k), x, y, half, half, 0.0, k * step, stairs_rgba))
                start_height = arguments.steps * step

            if kind == "rubble" and stone > 0.0:
                # One stone in every cell outside of the platform, flat top, random size, position and height
                cells = int(math.floor(arguments.rubble_size / arguments.stone_cell))
                origin = -0.5 * cells * arguments.stone_cell
                for i in range(cells):
                    for j in range(cells):
                        cell_x = origin + (i + 0.5) * arguments.stone_cell
                        cell_y = origin + (j + 0.5) * arguments.stone_cell
                        # Cells that overlap the platform (not only touch it)
                        if (abs(cell_x) - 0.5 * arguments.stone_cell < platform - 1e-9 and
                                abs(cell_y) - 0.5 * arguments.stone_cell < platform - 1e-9):
                            continue
                        size_x = generator.uniform(arguments.minimum_stone_size, arguments.stone_cell)
                        size_y = generator.uniform(arguments.minimum_stone_size, arguments.stone_cell)
                        offset_x = generator.uniform(-0.5, 0.5) * (arguments.stone_cell - size_x)
                        offset_y = generator.uniform(-0.5, 0.5) * (arguments.stone_cell - size_y)
                        stone_height = generator.uniform(arguments.minimum_stone_height_factor * stone, stone)
                        geoms.append(column("{}_stone_{}_{}".format(name, i, j), x + cell_x + offset_x,
                                            y + cell_y + offset_y, 0.5 * size_x, 0.5 * size_y, 0.0, stone_height,
                                            stone_rgba))

            sites.append((name, x, y, start_height))

    # Flat plaza around all tiles
    outer_x = 0.5 * width + arguments.border
    outer_y = 0.5 * height + arguments.border
    geoms.append(column("border_front", 0.5 * (0.5 * width + outer_x), 0.0, 0.5 * arguments.border, outer_y, bottom,
                        0.0, plaza_rgba))
    geoms.append(column("border_back", -0.5 * (0.5 * width + outer_x), 0.0, 0.5 * arguments.border, outer_y, bottom,
                        0.0, plaza_rgba))
    geoms.append(column("border_left", 0.0, 0.5 * (0.5 * height + outer_y), 0.5 * width, 0.5 * arguments.border,
                        bottom, 0.0, plaza_rgba))
    geoms.append(column("border_right", 0.0, -0.5 * (0.5 * height + outer_y), 0.5 * width, 0.5 * arguments.border,
                        bottom, 0.0, plaza_rgba))

    lines = []
    lines.append("<!--")
    lines.append("  Generated by scripts/generate_terrain_scene.py (seed {}), do not edit, generate it again.".format(
        arguments.seed))
    lines.append("  Training scene: grid of terrain tiles, rows: {}, columns: levels 0-{} (level 0 is flat).".format(
        ", ".join(kinds), levels - 1))
    lines.append("  Step heights [m]: {}, stone heights [m]: {}, {} height changes of {} m deep steps.".format(
        ", ".join("{:g}".format(value) for value in arguments.step_heights),
        ", ".join("{:g}".format(value) for value in arguments.stone_heights), arguments.steps, arguments.step_depth))
    lines.append("  Rules of scenes (checked at loading): terrain geoms are in the world body and in group 2, robot")
    lines.append("  geoms are not in group 2, start places are sites start_* of the world body on flat horizontal")
    lines.append("  ground, terrain is seen from above (no overhangs). The plaza is at z = 0, the infinite ground")
    lines.append("  plane is at the bottom of the plaza slab ({:.2f} m), outside of the plaza ({:g} m border).".format(
        bottom, arguments.border))
    lines.append("-->")
    lines.append('<mujoco model="terrain_grid">')
    lines.append('  <include file="{}"/>'.format(arguments.robot))
    lines.append("")
    lines.append('  <option timestep="0.001" integrator="implicitfast" cone="elliptic">')
    lines.append("    <!-- State is not reset silently when the simulation is unstable, the simulator reports an "
                 "error -->")
    lines.append('    <flag autoreset="disable"/>')
    lines.append("  </option>")
    lines.append("")
    lines.append('  <statistic center="0 0 0" extent="{:.1f}"/>'.format(0.5 * max(width, height)))
    lines.append("")
    lines.append("  <asset>")
    lines.append('    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.75 0.8 0.9" rgb2="0.95 0.95 0.97" '
                 'width="512" height="512"/>')
    lines.append("  </asset>")
    lines.append("")
    lines.append("  <default>")
    lines.append('    <default class="terrain">')
    lines.append('      <geom group="2" contype="1" conaffinity="0" condim="3" friction="0.8"/>')
    lines.append("    </default>")
    lines.append("  </default>")
    lines.append("")
    lines.append("  <worldbody>")
    lines.append('    <light pos="0 0 10" dir="0.3 0.2 -1" directional="true" castshadow="true"/>')
    lines.append('    <geom name="ground" class="terrain" type="plane" pos="0 0 {:.4f}" size="0 0 0.1" '
                 'rgba="0.5 0.55 0.5 1"/>'.format(bottom))
    lines.append("")
    lines += geoms
    lines.append("")
    for name, x, y, z in sites:
        lines.append('    <site name="start_{}" pos="{:.4f} {:.4f} {:.4f}"/>'.format(name, x, y, z))
    lines.append("  </worldbody>")
    lines.append("</mujoco>")

    with open(arguments.output, "w") as output:
        output.write("\n".join(lines) + "\n")
    print("{}: {} geoms, {} start places, plaza {:.1f} x {:.1f} m".format(arguments.output, len(geoms) + 1,
                                                                         len(sites), 2.0 * outer_x, 2.0 * outer_y))


if __name__ == "__main__":
    main()
