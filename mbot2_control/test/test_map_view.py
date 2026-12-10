import math

from mbot2_control.map_view import legend, render


def state():
    return {
        'goal': None,
        'robots': {'mbot1': {'x': 0.2, 'y': 0.2, 'heading': 0.0, 'state': 'FOLLOW'},
                   'mbot2': {'x': 0.6, 'y': 0.4, 'heading': math.pi / 2,
                             'state': 'TURNING'}},
        'junctions': [
            {'id': 0, 'kind': 'START', 'x': 0.2, 'y': 0.2, 'branches': {
                0: {'status': 'OPEN', 'owner': None,
                    'leads_to': {'node': 1, 'enter_dir': 2}}}},
            {'id': 1, 'kind': 'JUNCTION', 'x': 0.6, 'y': 0.2, 'branches': {
                2: {'status': 'OPEN', 'owner': None,
                    'leads_to': {'node': 0, 'enter_dir': 0}},
                1: {'status': 'CLAIMED', 'owner': 'mbot2', 'leads_to': None},
                0: {'status': 'OPEN', 'owner': None, 'leads_to': None},
                3: {'status': 'BLOCKED', 'owner': None, 'leads_to': None}}},
        ],
        'assignments': {},
    }


def test_map_shows_links_arms_and_robots():
    lines = render(state(), colour=False).split('\n')
    text = '\n'.join(lines)
    row = next(line for line in lines if '+' in line)  # the y = 0.2 row
    assert '1' in row and '-' in row  # robot 1 on START, link to the junction
    assert '?' in row  # open arm to the east
    assert '~' in text and '#' in text  # claimed (north) and blocked (south)
    assert '2' in text


def test_walked_path_is_drawn_only_when_given():
    trail = [(0.2, 0.6), (0.6, 0.6)]
    assert ':' not in render(state(), colour=False)
    assert ':' in render(state(), trail, colour=False)


def test_legend_counts_the_arms():
    text = legend(state(), 'mbot1', colour=False)
    assert 'ยังไม่ไป 1' in text and 'กำลังสำรวจ 1' in text and 'ตัน 1' in text
    assert 'กิ่งเชื่อมแล้ว 1' in text
    assert 'mbot1' in text and 'กำลังแสดงเส้นทาง' in text


def test_empty_state_says_so():
    assert 'ยังไม่มีข้อมูล' in render({}, colour=False)
