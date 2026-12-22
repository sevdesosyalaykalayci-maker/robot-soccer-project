"""
Date: 22.12.2026
Developed by: Sevde Aykalayci
Project: EE 451 Term Project 2026, phase two (ROS 2 package robocup_team)
Summary: Tests of the blocking defender (role D), no ROS needed:
             python3 -m pytest test/test_defender.py -q
"""
import math

from robocup_team.field import Field
from robocup_team.player import Player


def play(me, ball, enemy, seconds=0.5):
    """
    Summary: Lets role D decide for a while in a frozen situation.
    Input: me (x, y, heading), ball (x, y), enemy (x, y), seconds
    Output: (player, last status)
    Additional info: -
    """
    player = Player(Field(), 'red', 'red_3', ['red_1', 'red_2'], ['blue_1'], 'D')
    status = None
    for step in range(int(seconds / 0.02)):
        time = 0.02 * step
        player.on_pose('red_3', me[0], me[1], me[2], time)
        player.on_pose('ball', ball[0], ball[1], 0.0, time)
        player.on_pose('blue_1', enemy[0], enemy[1], math.pi, time)
        _, status = player.tick(time, 0.02)
    return player, status


def test_blocks_an_attack_from_the_goal_side():
    """
    Summary: Enemy pushes the ball at our goal: block point between ball and goal, outside our area.
    Input: -
    Output: - (pytest assertion)
    Additional info: -
    """
    player, status = play((-1.0, 0.8, 0.0), (-0.6, 0.0), (-0.38, 0.0))
    assert status['mode'] == 'block'
    world = player.world
    x, y = player.role.block_point(world.my_track(), world.ball, world.robots['blue_1'])
    assert x < world.ball.x
    assert player.role.field.own_penalty_area.signed_distance(x, y)[0] > 0.165


def test_no_block_without_an_attack():
    """
    Summary: Enemy pushing away from our goal, or no enemy at the ball: normal zone play.
    Input: -
    Output: - (pytest assertion)
    Additional info: -
    """
    assert play((-1.2, 0.8, 0.0), (-0.6, 0.0), (-0.82, 0.0))[1]['mode'] != 'block'
    assert play((-1.2, 0.8, 0.0), (-0.6, 0.0), (1.5, 0.0))[1]['mode'] != 'block'


def test_does_not_hold_a_still_ball_forever():
    """
    Summary: Rule 7: with a still ball the defender plays it after BLOCK_PATIENCE.
    Input: -
    Output: - (pytest assertion)
    Additional info: -
    """
    assert play((-1.0, 0.0, 1.57), (-0.6, 0.0), (-0.38, 0.0), 4.0)[1]['mode'] != 'block'


def test_no_robot_in_the_halved_area():
    """
    Summary: Rule change: with empty_areas also the goalkeeper stays outside the smaller area.
    Input: -
    Output: - (pytest assertion)
    Additional info: robot radius 0.165 m.
    """
    field = Field()
    field.scale_penalty_areas(0.5, 1.0)
    assert field.own_penalty_area.x_max == -2.5
    assert field.enemy_penalty_area.x_min == 2.5
    for role in ('K', 'D'):
        player = Player(field, 'red', 'red_3', ['red_1', 'red_2'], ['blue_1'], role, {'empty_areas': True})
        x, y = -1.0, 0.0
        heading = math.pi
        for step in range(1000):                # ball in our area, robot drives by itself
            time = 0.02 * step
            player.on_pose('red_3', x, y, heading, time)
            player.on_pose('ball', -2.7, 0.0, 0.0, time)
            (left, right), _ = player.tick(time, 0.02)
            v, w = 0.018 * (left + right), 0.036 * (right - left) / 0.26
            x, y, heading = x + 0.02 * v * math.cos(heading), y + 0.02 * v * math.sin(heading), heading + 0.02 * w
            assert field.own_penalty_area.signed_distance(x, y)[0] > 0.165


def two_defenders(ball_y, left=(-1.5, 0.7), right=(-1.5, -0.7), ball_x=-0.6):
    """
    Summary: Lets both defenders decide for 1 s in a frozen situation.
    Input: ball_y, positions of the left and the right defender, ball_x
    Output: (mode of the left, mode of the right defender)
    Additional info: -
    """
    names = ['left', 'right']
    modes = []
    for me in names:
        mate = names[1 - names.index(me)]
        player = Player(Field(), 'red', me, [mate, 'striker'], ['blue_1'], 'D',
                        {'attacker_robot': 'striker', 'defender_robot': 'left,right', 'empty_areas': True})
        for step in range(50):
            time = 0.02 * step
            player.on_pose('left', left[0], left[1], 0.0, time)
            player.on_pose('right', right[0], right[1], 0.0, time)
            player.on_pose('striker', 0.0, 0.0, 0.0, time)
            player.on_pose('blue_1', 2.0, 0.0, math.pi, time)
            player.on_pose('ball', ball_x, ball_y, 0.0, time)
            _, status = player.tick(time, 0.02)
        modes.append(status['mode'])
    return modes


def test_each_defender_has_its_side():
    """
    Summary: The defender of the ball's side plays, the other covers.
    Input: -
    Output: - (pytest assertion)
    Additional info: -
    """
    left, right = two_defenders(0.8)
    assert left != 'cover' and right == 'cover'
    left, right = two_defenders(-0.8)
    assert left == 'cover' and right != 'cover'


def test_one_plays_on_the_middle_line():
    """
    Summary: On the middle line exactly one defender goes to the ball.
    Input: -
    Output: - (pytest assertion)
    Additional info: -
    """
    for ball_y in (-0.2, 0.0, 0.2):
        assert two_defenders(ball_y).count('cover') == 1


def test_helps_and_plays_alone():
    """
    Summary: Beaten partner -> the other one helps; removed partner -> no covering.
    Input: -
    Output: - (pytest assertion)
    Additional info: -
    """
    left, right = two_defenders(0.8, left=(-0.2, 0.8), right=(-1.8, -0.3))
    assert left == 'cover' and right != 'cover'
    left, right = two_defenders(0.8, left=(-9.0, 9.0))
    assert right != 'cover'
