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


def role_d(ball, enemy, attacker, ball_velocity=0.0, seconds=1.0):
    """
    Summary: Role D at (-1.4, 0.3) with a ball that moves along x.
    Input: ball (x, y) at the end, enemy, attacker, ball_velocity (m/s), seconds
    Output: (player, status)
    Additional info: the enemy moves with the ball.
    """
    field = Field()
    field.scale_penalty_areas(0.5, 1.0)
    player = Player(field, 'red', 'red_3', ['red_1', 'red_2'], ['blue_1'], 'D',
                    {'empty_areas': True, 'attacker_robot': 'red_2', 'defender_robot': 'red_3'})
    status = None
    steps = int(seconds / 0.02)
    for step in range(steps):
        time = 0.02 * step
        shift = ball_velocity * (time - 0.02 * (steps - 1))
        player.on_pose('red_3', -1.4, 0.3, 1.57, time)
        player.on_pose('red_2', attacker[0], attacker[1], 0.0, time)
        player.on_pose('ball', ball[0] + shift, ball[1], 0.0, time)
        player.on_pose('blue_1', enemy[0] + shift, enemy[1], math.pi, time)
        _, status = player.tick(time, 0.02)
    return player, status


def test_guards_on_the_ball_line_when_an_enemy_is_near():
    """
    Summary: Ball in the enemy half with an enemy at it: stand between ball and goal, not aside.
    Input: -
    Output: - (pytest assertion)
    Additional info: before, the defender went 1-2 m to the side.
    """
    player, _ = role_d((0.6, 0.8), (0.9, 0.8), (0.2, 0.7))
    x, y = player.role.support_point(player.world, player.world.ball)
    on_line = 0.8 * (x + 3.0) / 3.6
    assert abs(y - on_line) < 0.05


def test_blocks_in_midfield_only_a_coming_ball():
    """
    Summary: Midfield: block an advancing enemy, but not at a still ball or when our attacker has it.
    Input: -
    Output: - (pytest assertion)
    Additional info: -
    """
    enemy = (0.22, 0.0)
    assert role_d((0.0, 0.0), enemy, (0.5, 1.5), -0.3)[1]['mode'] == 'block'
    assert role_d((0.0, 0.0), enemy, (0.5, 1.5), 0.0)[1]['mode'] != 'block'
    assert role_d((0.0, 0.0), enemy, (-0.3, 0.0), -0.3)[1]['mode'] != 'block'


def test_stays_back_without_the_attacker():
    """
    Summary: Attacker removed from the field: the defender does not chase the ball into the enemy half.
    Input: -
    Output: - (pytest assertion)
    Additional info: -
    """
    player, status = role_d((1.0, 0.0), (1.3, 0.0), (-9.0, 9.0))
    assert status['mode'].startswith('support')
