#!/usr/bin/env python3
"""Validate the tracked simulation against the non-negotiable Eurobot ground truth."""

from __future__ import annotations

import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[1]
GROUND_TRUTH_PATH = REPO_ROOT / 'src' / 'eurobot_gazebo' / 'config' / 'ground_truth.json'
WORLD_PATH = REPO_ROOT / 'src' / 'eurobot_gazebo' / 'worlds' / 'eurobot_2026_field.sdf'


def close_enough(left: float, right: float, tolerance: float = 1e-4) -> bool:
    return abs(left - right) <= tolerance


def parse_pose(text: str) -> list[float]:
    return [float(value) for value in text.split()]


def parse_box_size(box_element: ET.Element) -> list[float]:
    return [float(value) for value in box_element.findtext('size', default='').split()]


def parse_plane_size(plane_element: ET.Element) -> list[float]:
    return [float(value) for value in plane_element.findtext('size', default='').split()]


def parse_rgba(text: str) -> list[float]:
    values = [float(value) for value in text.split()]
    return values[:3]


def require(condition: bool, errors: list[str], message: str) -> None:
    if not condition:
        errors.append(message)


def find_direct_child(parent: ET.Element, tag: str, name: str | None = None) -> ET.Element | None:
    for child in parent.findall(tag):
        if name is None or child.attrib.get('name') == name:
            return child
    return None


def assert_pose(actual: list[float], expected: list[float], errors: list[str], context: str) -> None:
    require(len(actual) == len(expected), errors, f'{context}: pose length mismatch')
    if len(actual) != len(expected):
        return
    for index, (left, right) in enumerate(zip(actual, expected)):
        require(close_enough(left, right), errors, f'{context}: pose[{index}] expected {right} got {left}')


def assert_size(actual: list[float], expected: list[float], errors: list[str], context: str) -> None:
    require(len(actual) == len(expected), errors, f'{context}: size length mismatch')
    if len(actual) != len(expected):
        return
    for index, (left, right) in enumerate(zip(actual, expected)):
        require(close_enough(left, right), errors, f'{context}: size[{index}] expected {right} got {left}')


def assert_color(actual: list[float], expected: list[float], errors: list[str], context: str) -> None:
    for index, (left, right) in enumerate(zip(actual, expected)):
        require(close_enough(left, right), errors, f'{context}: color[{index}] expected {right} got {left}')


def validate_world(ground_truth: dict) -> list[str]:
    errors: list[str] = []
    root = ET.parse(WORLD_PATH).getroot()
    world = root.find('world')
    require(world is not None, errors, 'SDF world element is missing')
    if world is None:
        return errors

    models = {model.attrib['name']: model for model in world.findall('model')}
    field = ground_truth['field']
    colors = ground_truth['colors']
    game = ground_truth['game_elements']

    table = models.get('eurobot_table')
    require(table is not None, errors, 'eurobot_table model is missing')
    if table is None:
        return errors

    table_collision = find_direct_child(table, 'link', 'table_collision')
    require(table_collision is not None, errors, 'table_collision link is missing')
    if table_collision is not None:
        collision_box = table_collision.find('./collision/geometry/box')
        require(collision_box is not None, errors, 'table_collision box is missing')
        if collision_box is not None:
            actual_size = parse_box_size(collision_box)
            assert_size(actual_size[:2], field['table_size_m'], errors, 'table size')

    playmat_visual = find_direct_child(table, 'link', 'playmat_visual')
    require(playmat_visual is not None, errors, 'playmat_visual link is missing')
    if playmat_visual is not None:
        plane = playmat_visual.find('./visual/geometry/plane')
        box = playmat_visual.find('./visual/geometry/box')
        require(plane is not None or box is not None, errors, 'playmat_visual plane or box is missing')
        if plane is not None:
            assert_size(parse_plane_size(plane), field['table_size_m'], errors, 'playmat plane size')
        elif box is not None:
            assert_size(parse_box_size(box)[:2], field['table_size_m'], errors, 'playmat box size')

    north_wall = find_direct_child(table, 'link', 'north_wall')
    south_wall = find_direct_child(table, 'link', 'south_wall')
    west_wall = find_direct_child(table, 'link', 'west_wall')
    east_wall = find_direct_child(table, 'link', 'east_wall')
    for name, link, expected in [
        ('north_wall', north_wall, [field['table_size_m'][0] + 2 * field['border_thickness_m'], field['border_thickness_m'], field['border_height_m']]),
        ('south_wall', south_wall, [field['table_size_m'][0] + 2 * field['border_thickness_m'], field['border_thickness_m'], field['border_height_m']]),
        ('west_wall', west_wall, [field['border_thickness_m'], field['table_size_m'][1] + 2 * field['border_thickness_m'], field['border_height_m']]),
        ('east_wall', east_wall, [field['border_thickness_m'], field['table_size_m'][1] + 2 * field['border_thickness_m'], field['border_height_m']]),
    ]:
        require(link is not None, errors, f'{name} link is missing')
        if link is None:
            continue
        box = link.find('./collision/geometry/box')
        require(box is not None, errors, f'{name} collision box is missing')
        if box is not None:
            assert_size(parse_box_size(box), expected, errors, name)

    estrade = find_direct_child(table, 'link', 'estrade_deck')
    require(estrade is not None, errors, 'estrade_deck link is missing')
    if estrade is not None:
        pose = parse_pose(estrade.findtext('pose', default=''))
        expected_center_y = field['table_size_m'][1] - field['grenier_size_m'][1] / 2.0
        assert_pose(pose, [1.5, expected_center_y, field['grenier_top_height_m'] - 0.006, 0.0, 0.0, 0.0], errors, 'estrade pose')
        box = estrade.find('./collision/geometry/box')
        require(box is not None, errors, 'estrade box is missing')
        if box is not None:
            assert_size(parse_box_size(box), [field['grenier_size_m'][0], field['grenier_size_m'][1], 0.012], errors, 'estrade size')

    model_names = list(models)
    hazelnut_names = [name for name in model_names if name.startswith('hazelnut_crate')]
    empty_names = [name for name in model_names if name.startswith('empty_crate')]
    cursor_names = [name for name in model_names if name.startswith('cursor_')]
    require(len(hazelnut_names) == game['hazelnut_crates_total'], errors, f'hazelnut crate count expected {game["hazelnut_crates_total"]} got {len(hazelnut_names)}')
    require(len(empty_names) == game['empty_black_crates_total'], errors, f'empty crate count expected {game["empty_black_crates_total"]} got {len(empty_names)}')
    require(len(cursor_names) == 2, errors, f'cursor count expected 2 got {len(cursor_names)}')

    expected_crate_size = game['crate_size_m']
    for cursor_name, cursor_data in ground_truth['cursor_models'].items():
        model = models.get(cursor_name)
        require(model is not None, errors, f'{cursor_name} model missing')
        if model is None:
            continue
        assert_pose(parse_pose(model.findtext('pose', default='')), cursor_data['pose'], errors, f'{cursor_name} pose')
        box = model.find('./link/collision/geometry/box')
        require(box is not None, errors, f'{cursor_name} collision box missing')
        if box is not None:
            assert_size(parse_box_size(box), cursor_data['size_m'], errors, f'{cursor_name} size')
        ambient = model.findtext('./link/visual/material/ambient', default='')
        assert_color(parse_rgba(ambient), colors[cursor_data['color']], errors, f'{cursor_name} color')

    for fridge in ground_truth['fridge_pairs']:
        for key, expected_color in [('yellow_model', 'yellow'), ('blue_model', 'blue')]:
            model_name = fridge[key]
            pose_key = key.replace('_model', '_pose')
            model = models.get(model_name)
            require(model is not None, errors, f'{model_name} missing')
            if model is None:
                continue
            assert_pose(parse_pose(model.findtext('pose', default='')), fridge[pose_key], errors, f'{model_name} pose')
            box = model.find('./link/collision/geometry/box')
            require(box is not None, errors, f'{model_name} collision box missing')
            if box is not None:
                assert_size(parse_box_size(box), expected_crate_size, errors, f'{model_name} size')
            ambient = model.findtext('./link/visual/material/ambient', default='')
            assert_color(parse_rgba(ambient), colors[expected_color], errors, f'{model_name} color')

    for zone_name, zone in ground_truth['loading_zones'].items():
        team_color = colors[zone['team_color']]
        for index, pose in enumerate(zone['bottom_poses'], start=1):
            model_name = f"{zone['bottom_prefix']}{index:02d}"
            model = models.get(model_name)
            require(model is not None, errors, f'{model_name} missing')
            if model is None:
                continue
            assert_pose(parse_pose(model.findtext('pose', default='')), pose, errors, f'{model_name} pose')
            box = model.find('./link/collision/geometry/box')
            require(box is not None, errors, f'{model_name} collision box missing')
            if box is not None:
                assert_size(parse_box_size(box), expected_crate_size, errors, f'{model_name} size')
            ambient = model.findtext('./link/visual/material/ambient', default='')
            assert_color(parse_rgba(ambient), team_color, errors, f'{model_name} color')
        for index, pose in enumerate(zone['top_poses'], start=1):
            model_name = f"{zone['top_prefix']}{index:02d}"
            model = models.get(model_name)
            require(model is not None, errors, f'{model_name} missing')
            if model is None:
                continue
            assert_pose(parse_pose(model.findtext('pose', default='')), pose, errors, f'{model_name} pose')
            box = model.find('./link/collision/geometry/box')
            require(box is not None, errors, f'{model_name} collision box missing')
            if box is not None:
                assert_size(parse_box_size(box), expected_crate_size, errors, f'{model_name} size')
            ambient = model.findtext('./link/visual/material/ambient', default='')
            assert_color(parse_rgba(ambient), colors['black'], errors, f'{model_name} color')

    for pickup_zone in ground_truth['pickup_zones']:
        zone_colors: list[str] = []
        for model_name, pose, color_name in zip(pickup_zone['models'], pickup_zone['poses'], pickup_zone['colors']):
            model = models.get(model_name)
            require(model is not None, errors, f'{model_name} missing')
            if model is None:
                continue
            zone_colors.append(color_name)
            assert_pose(parse_pose(model.findtext('pose', default='')), pose, errors, f'{model_name} pose')
            box = model.find('./link/collision/geometry/box')
            require(box is not None, errors, f'{model_name} collision box missing')
            if box is not None:
                assert_size(parse_box_size(box), expected_crate_size, errors, f'{model_name} size')
            ambient = model.findtext('./link/visual/material/ambient', default='')
            assert_color(parse_rgba(ambient), colors[color_name], errors, f'{model_name} color')
        require(zone_colors.count('blue') == 2, errors, f'{pickup_zone["zone"]} should contain 2 blue crates')
        require(zone_colors.count('yellow') == 2, errors, f'{pickup_zone["zone"]} should contain 2 yellow crates')

    return errors


def validate_contract_files(ground_truth: dict) -> list[str]:
    errors: list[str] = []
    software_only = (REPO_ROOT / 'src' / 'simulation' / 'launch' / 'software_only.launch.py').read_text()
    blue_launch = (REPO_ROOT / 'src' / 'eurobot2026_bt' / 'launch' / 'blue_side.launch.py').read_text()
    yellow_launch = (REPO_ROOT / 'src' / 'eurobot2026_bt' / 'launch' / 'yellow_side.launch.py').read_text()
    static_launch = (REPO_ROOT / 'src' / 'eurobot2026_bt' / 'launch' / 'static_navigation.launch.py').read_text()
    gazebo_launch = (REPO_ROOT / 'src' / 'eurobot_gazebo' / 'launch' / 'gazebo_foundation.launch.py').read_text()
    urdf = (REPO_ROOT / 'src' / 'eurobot_description' / 'urdf' / 'eurobot_base.urdf.xacro').read_text()

    for context, text in [
        ('software_only.launch.py', software_only),
        ('blue_side.launch.py', blue_launch),
        ('yellow_side.launch.py', yellow_launch),
        ('static_navigation.launch.py', static_launch),
    ]:
        require("'use_sim': 'true'" in text or "default_value='false'" in text, errors, f'{context} is missing simulation launch wiring')

    require("'simulate_odom': 'true'" in software_only, errors, 'software_only.launch.py should force simulate_odom for dry-runs')
    require('sim_adapters.launch.py' in blue_launch, errors, 'blue_side.launch.py should include sim_adapters.launch.py')
    require('sim_adapters.launch.py' in yellow_launch, errors, 'yellow_side.launch.py should include sim_adapters.launch.py')
    require('sim_adapters.launch.py' in static_launch, errors, 'static_navigation.launch.py should include sim_adapters.launch.py')
    require("package='ros_gz_bridge'" in gazebo_launch, errors, 'gazebo foundation should bridge /clock with ros_gz_bridge')
    require("package='ros_gz_sim'" in gazebo_launch, errors, 'gazebo foundation should spawn the robot with ros_gz_sim')
    require("package='controller_manager'" in gazebo_launch, errors, 'gazebo foundation should spawn ros2_control controllers')
    require('GZ_SIM_SYSTEM_PLUGIN_PATH' in gazebo_launch, errors, 'gazebo foundation should export Gazebo system plugin paths')
    require('IGN_GAZEBO_SYSTEM_PLUGIN_PATH' in gazebo_launch, errors, 'gazebo foundation should export Ignition Gazebo system plugin paths')
    require('gz_ros2_control/GazeboSimSystem' in urdf or 'ign_ros2_control/IgnitionSystem' in urdf, errors, 'robot URDF should use gz_ros2_control or ign_ros2_control hardware interface')
    require('libgz_ros2_control-system.so' in urdf or 'libign_ros2_control-system.so' in urdf, errors, 'robot URDF should load the gz_ros2_control or ign_ros2_control plugin')

    for team, pose in ground_truth['spawn_poses'].items():
        pose_signature = f"'{pose['x']}'"
        require(pose_signature in software_only or pose_signature in gazebo_launch, errors, f'{team} spawn pose is not reflected in launch files')

    return errors


def main() -> int:
    if not GROUND_TRUTH_PATH.exists():
        print(f'Ground truth file missing: {GROUND_TRUTH_PATH}', file=sys.stderr)
        return 1
    if not WORLD_PATH.exists():
        print(f'World file missing: {WORLD_PATH}', file=sys.stderr)
        return 1

    ground_truth = json.loads(GROUND_TRUTH_PATH.read_text())
    errors = validate_world(ground_truth)
    errors.extend(validate_contract_files(ground_truth))

    if errors:
        print('Simulation ground truth validation failed:')
        for error in errors:
            print(f' - {error}')
        return 1

    print('Simulation ground truth validation passed.')
    print(f'Validated world: {WORLD_PATH}')
    print(f'Validated ground truth: {GROUND_TRUTH_PATH}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
