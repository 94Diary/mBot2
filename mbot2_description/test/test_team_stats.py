import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))
from team_stats import TeamStats  # noqa: E402


def state(**robots):
    return {'robots': {name: {'state': s, 'x': x, 'y': y}
                       for name, (s, x, y) in robots.items()}}


def test_goal_times_and_all_reached_needs_every_expected_robot():
    stats = TeamStats(expected_robots=2)
    stats.on_state(10.0, 1.0, state(mbot1=('FOLLOW', 0, 0), mbot2=('FOLLOW', 1, 0)))
    stats.on_state(50.0, 2.0, state(mbot1=('GOAL_REACHED', 3, 0), mbot2=('FOLLOW', 2, 0)))
    s = stats.summary(wall_now=3.0)
    assert s['goal_reached_sim_t'] == {'mbot1': 50.0}
    assert s['all_reached_sim_t'] is None
    stats.on_state(80.0, 4.0, state(mbot1=('GOAL_REACHED', 3, 0), mbot2=('GOAL_REACHED', 3, 1)))
    assert stats.summary(wall_now=5.0)['all_reached_sim_t'] == 80.0


def test_missing_robot_blocks_all_reached():
    stats = TeamStats(expected_robots=3)
    stats.on_state(5.0, 1.0, state(mbot1=('GOAL_REACHED', 0, 0), mbot2=('GOAL_REACHED', 0, 0)))
    assert stats.summary(wall_now=2.0)['all_reached_sim_t'] is None


def test_messages_before_clock_are_ignored_for_timing():
    stats = TeamStats(expected_robots=1)
    stats.on_state(0.0, 0.5, state(mbot1=('GOAL_REACHED', 0, 0)))  # latched, no /clock yet
    assert stats.summary(wall_now=1.0)['goal_reached_sim_t'] == {}
    stats.on_state(7.0, 1.5, state(mbot1=('GOAL_REACHED', 0, 0)))
    assert stats.summary(wall_now=2.0)['goal_reached_sim_t'] == {'mbot1': 7.0}


def test_state_entries_counted_on_change_only():
    stats = TeamStats(expected_robots=1)
    for t, s in [(1, 'FOLLOW'), (2, 'JUNCTION_SCAN'), (3, 'JUNCTION_SCAN'),
                 (4, 'FOLLOW'), (5, 'JUNCTION_SCAN'), (6, 'LINE_LOST')]:
        stats.on_state(float(t), float(t), state(mbot1=(s, t, 0)))
    entries = stats.summary(wall_now=7.0)['state_entries']['mbot1']
    assert entries['JUNCTION_SCAN'] == 2 and entries['LINE_LOST'] == 1


def test_idle_over_ten_seconds_counted_once_per_episode():
    stats = TeamStats(expected_robots=1)
    stats.on_state(1.0, 1.0, state(mbot1=('JUNCTION_PAUSE', 0.0, 0.0)))
    stats.on_state(9.0, 2.0, state(mbot1=('JUNCTION_PAUSE', 0.005, 0.0)))  # jitter, 8 s
    assert stats.summary(wall_now=2.0)['idle_over_10s'] == {'mbot1': 0}
    stats.on_state(12.0, 3.0, state(mbot1=('JUNCTION_PAUSE', 0.0, 0.01)))  # 11 s still
    stats.on_state(30.0, 4.0, state(mbot1=('JUNCTION_PAUSE', 0.0, 0.0)))  # same episode
    assert stats.summary(wall_now=4.0)['idle_over_10s'] == {'mbot1': 1}
    stats.on_state(31.0, 5.0, state(mbot1=('FOLLOW', 0.5, 0.0)))  # moved
    stats.on_state(45.0, 6.0, state(mbot1=('HOLDING', 0.5, 0.0)))  # idle again, 14 s
    s = stats.summary(wall_now=6.0)
    assert s['idle_over_10s'] == {'mbot1': 2}
    assert s['idle_seconds'] == {'mbot1': pytest.approx(29.0 + 14.0)}


def test_parked_robot_is_not_idle():
    stats = TeamStats(expected_robots=1)
    stats.on_state(1.0, 1.0, state(mbot1=('GOAL_REACHED', 0, 0)))
    stats.on_state(60.0, 2.0, state(mbot1=('GOAL_REACHED', 0, 0)))
    assert stats.summary(wall_now=2.0)['idle_over_10s'] == {'mbot1': 0}


def test_real_time_factor_uses_matching_spans():
    stats = TeamStats(expected_robots=1)
    stats.on_state(10.0, 100.0, state(mbot1=('FOLLOW', 0, 0)))
    stats.on_state(40.0, 200.0, state(mbot1=('FOLLOW', 1, 0)))
    s = stats.summary(wall_now=999.0)  # stopping late must not lower the factor
    assert s['real_time_factor'] == pytest.approx(30.0 / 100.0)
    assert s['sim_first_t'] == 10.0 and s['sim_last_t'] == 40.0


def test_empty_summary():
    s = TeamStats(expected_robots=2).summary(wall_now=1.0)
    assert s['real_time_factor'] is None and s['all_reached_sim_t'] is None
