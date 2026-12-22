"""
Date: 16.12.2026
Developed by: Tim Bendele
Project: EE 451 Term Project 2026, phase one - a three-robot soccer team for the
         robocup_sim simulation (ROS 2 package robocup_team)
Summary: Quick regression tests in the offline simulator (no ROS needed):
             python3 -m pytest test -q
"""
from robocup_team.field import Field
from robocup_team.testing.sim2d import Match


def red_fouls(m):
    """
    Summary: Number of fouls of the red team (hard collisions are counted once, as collisions).
    Input: a finished Match
    Output: number of fouls
    Additional info: -
    """
    f = m.summary()['fouls']['red']
    return f['collision'] + f['opp_box'] + f['own_box']


def test_no_collisions_against_careless_opponents():
    """
    Summary: Red causes no collision against three careless ball chasers.
    Input: -
    Output: - (pytest assertion)
    Additional info: -
    """
    # careless chasers can shove one of our robots into an area, so only the
    # collisions (which we would be responsible for) are checked here
    m = Match(['B', 'A', 'C'], ['chaser', 'chaser', 'chaser'], seed=0).run(90)
    assert m.summary()['fouls']['red']['collision'] == 0


def test_no_fouls_and_no_goal_against_pro():
    """
    Summary: Red commits no foul and concedes no goal against the test opponent in 90 s.
    Input: -
    Output: - (pytest assertion)
    Additional info: -
    """
    m = Match(['B', 'A', 'C'], ['pro_B', 'pro_A', 'pro_C'], seed=1).run(90)
    assert red_fouls(m) == 0
    assert m.score[1] == 0


def test_scores_against_random_walk():
    """
    Summary: Red scores against the random walk in 5 minutes.
    Input: -
    Output: - (pytest assertion)
    Additional info: -
    """
    m = Match(['B', 'A', 'C'], ['random', 'random', 'random'], seed=0).run(300)
    assert m.score[0] >= 1


def test_field_from_defaults():
    """
    Summary: The built-in field geometry is consistent.
    Input: -
    Output: - (pytest assertion)
    Additional info: -
    """
    f = Field()
    assert f.enemy_penalty_area.signed_distance(1.9, 0.0)[0] > 0.0
    assert f.inside(0.0, 0.0, 0.5)
    assert not f.inside(2.9, 2.4, 0.0)
