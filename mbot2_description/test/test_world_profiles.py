import os
import sys
import xml.etree.ElementTree as ET

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'launch'))
import world_profiles  # noqa: E402

WORLDS = os.path.join(HERE, '..', 'worlds')


def test_seed7_keeps_original_values():
    result = world_profiles.resolve(WORLDS, 'mbot2_seed7_maze')
    assert result['gz_name'] == 'mbot2_seed7_maze'
    assert result['spawns'][0] == ('mbot1', -1.95, -1.25, 0.0)
    assert result['junction_match_radius'] == 0.25


def test_gazebo_name_comes_from_sdf():
    assert world_profiles.resolve(WORLDS, 'Map1_Walled')['gz_name'] == 'Map1_FullyLined_16x16'
    assert world_profiles.resolve(WORLDS, 'Map2')['gz_name'] == 'Map2_FullyLined_16x16'


def test_map_spawns_on_start_plate():
    assert world_profiles.resolve(WORLDS, 'Map1')['spawns'][0][1:3] == (-3.25, 3.0)


@pytest.mark.parametrize('bad', ['../x', 'nope', '', 'a b', 'Map1.sdf'])
def test_bad_world_rejected(bad):
    with pytest.raises(ValueError):
        world_profiles.resolve(WORLDS, bad)


def _visual_pose(sdf_path, name):
    root = ET.parse(sdf_path).getroot()
    visual = next(v for v in root.iter('visual') if v.get('name') == name)
    return tuple(float(t) for t in visual.find('pose').text.split())


def test_maploop1_spawns_on_lead_in():
    world = world_profiles.resolve(WORLDS, 'MapLoop1')
    assert world['gz_name'] == 'MapLoop1'
    assert world['junction_match_radius'] == 0.2
    lead_x, lead_y = _visual_pose(world['file'], 'start_lead_in')[:2]
    node_x = lead_x + 0.44  # the lead-in ends on the first maze node
    xs = []
    for _, x, y, yaw in world['spawns']:
        assert y == pytest.approx(lead_y) and yaw == 0.0
        assert abs(x) <= 4.0 and abs(y) <= 4.0  # on the 8 m ground plane
        xs.append(x)
    # mbot1 in front, 0.25 m apart, first one 0.25 m before the node (as Map1)
    assert xs == pytest.approx([node_x - 0.25 * k for k in range(1, 6)])
    # robots 1-3 start with the front RGB sensor (8.5 cm ahead) over the lead-in line;
    # robots 4-5 wait behind the start box, as on Map1, and drive forward to find it
    for x in xs[:3]:
        assert lead_x - 0.46 <= x + 0.085 <= node_x


def test_up_to_five_robots_per_map():
    for name in ('Map1', 'Map1_Walled', 'Map2', 'mbot2_seed7_maze', 'MapLoop1'):
        world = world_profiles.resolve(WORLDS, name)
        spawns = world_profiles.spawns_for(world, '5')
        assert [s[0] for s in spawns] == ['mbot1', 'mbot2', 'mbot3', 'mbot4', 'mbot5']
        assert world_profiles.spawns_for(world, 2) == world['spawns'][:2]


@pytest.mark.parametrize('bad', ['0', '6', 'three', None])
def test_bad_robot_count_rejected(bad):
    world = world_profiles.resolve(WORLDS, 'Map1')
    with pytest.raises(ValueError):
        world_profiles.spawns_for(world, bad)
