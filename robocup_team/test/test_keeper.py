"""
Date: 22.12.2026
Developed by: Sevde Aykalayci
Project: EE 451 Term Project 2026, phase two (ROS 2 package robocup_team)
Summary: Tests of the goalkeeper (role K), the goal width and the shooting
         attacker (role Z2), no ROS needed:
             python3 -m pytest test/test_keeper.py -q
"""
import math

from robocup_team.field import Field
from robocup_team.player import Player
from robocup_team.roles import ROLES

RULES = {'empty_areas': True, 'keeper_in_area': True}


def small_area_field(goal_width=0.0):
    """
    Summary: The field after the rule change.
    Input: goal_width (m, 0 = unchanged)
    Output: Field
    Additional info: -
    """
    field = Field()
    field.scale_penalty_areas(0.5, 1.0)
    field.set_goal_width(goal_width)
    return field


def drive(field, start, ball, seconds, parameters=None):
    """
    Summary: Drives a goalkeeper without disturbances.
    Input: field, start (x, y, heading), ball(time) -> (x, y), seconds, parameters
    Output: (x, y, heading), last mode, smallest distance to our penalty area
    Additional info: ideal robot, no delay.
    """
    player = Player(field, 'red', 'red_1', ['red_2'], ['blue_1'], 'K', parameters or RULES)
    x, y, heading = start
    mode = ''
    closest = math.inf
    for step in range(int(seconds / 0.02)):
        time = 0.02 * step
        ball_x, ball_y = ball(time)
        player.on_pose('red_1', x, y, heading, time)
        player.on_pose('ball', ball_x, ball_y, 0.0, time)
        (left, right), status = player.tick(time, 0.02)
        mode = status['mode']
        speed, turn = 0.018 * (left + right), 0.036 * (right - left) / 0.26
        x += 0.02 * speed * math.cos(heading)
        y += 0.02 * speed * math.sin(heading)
        heading += 0.02 * turn
        closest = min(closest, field.own_penalty_area.signed_distance(x, y)[0])
    return (x, y, heading), mode, closest


def test_goes_to_its_line_and_follows_the_ball():
    """
    Summary: From the start pose to the line in front of the goal, on the side of the ball.
    Input: -
    Output: - (pytest assertion)
    Additional info: -
    """
    (x, y, _), mode, _ = drive(small_area_field(), (-1.8, 0.0, 0.0), lambda time: (-1.0, 1.5), 15.0)
    assert mode == 'keeper_line'
    assert abs(x + 2.7) < 0.1
    assert 0.1 < y < 0.6


def test_outside_the_area_if_the_rule_says_so():
    """
    Summary: keeper_in_area: false -> the goalkeeper never touches our area.
    Input: -
    Output: - (pytest assertion)
    Additional info: robot radius 0.165 m.
    """
    parameters = {'empty_areas': True, 'keeper_in_area': False}
    _, _, closest = drive(small_area_field(), (-1.8, 0.0, 0.0), lambda time: (-1.0, 1.0), 15.0, parameters)
    assert closest > 0.165


def test_clears_only_a_ball_in_front_of_it():
    """
    Summary: Slow ball in our area: clear it; ball between us and the goal line: do not push it in.
    Input: -
    Output: - (pytest assertion)
    Additional info: -
    """
    field = small_area_field()
    full_area = Field()
    assert drive(full_area, (-2.7, 0.0, 1.57), lambda time: (-2.3, 0.3), 0.1)[1] == 'keeper_clear'
    assert drive(field, (-2.6, 0.0, 1.57), lambda time: (-2.9, 0.4), 0.1)[1] != 'keeper_clear'
    # beside us there is no room to get behind the ball: never the attacker manoeuvre there
    assert drive(field, (-2.71, -0.28, 1.57), lambda time: (-2.57, -0.5), 3.0)[1] != 'keeper_clear'


def test_ball_beside_it_is_pushed_along_the_line_without_turning():
    """
    Summary: Slow ball in our area beside the keeper (real robot 22.12.): push it outwards along the line.
    Input: -
    Output: - (pytest assertion)
    Additional info: the ball is carried by a simple contact model; the keeper
                     must keep its heading (no turning on the spot) and the
                     ball must leave the area to the side, not towards the goal.
    """
    field = small_area_field()
    player = Player(field, 'red', 'red_1', ['red_2'], ['blue_1'], 'K', RULES)
    x, y, heading = -2.71, 0.1, 0.5 * math.pi
    ball_x, ball_y = -2.62, 0.5
    modes = set()
    largest_turn = 0.0
    for step in range(int(8.0 / 0.02)):
        time = 0.02 * step
        player.on_pose('red_1', x, y, heading, time)
        player.on_pose('ball', ball_x, ball_y, 0.0, time)
        (left, right), status = player.tick(time, 0.02)
        modes.add(status['mode'])
        speed, turn = 0.018 * (left + right), 0.036 * (right - left) / 0.26
        x += 0.02 * speed * math.cos(heading)
        y += 0.02 * speed * math.sin(heading)
        heading += 0.02 * turn
        largest_turn = max(largest_turn, abs(heading - 0.5 * math.pi))
        distance = math.hypot(ball_x - x, ball_y - y)
        if distance < 0.215:        # contact: the round robot pushes the ball away from its centre
            ball_x = x + (ball_x - x) * 0.215 / distance
            ball_y = y + (ball_y - y) * 0.215 / distance
    assert 'keeper_sweep' in modes and 'keeper_clear' not in modes
    assert largest_turn < 0.6
    assert not field.own_penalty_area.contains(ball_x, ball_y, 0.0)
    assert ball_x > -2.71           # pushed forwards / sideways, not towards the goal line


def test_goal_width_changes_the_reach():
    """
    Summary: With a wider goal the goalkeeper goes further to the side.
    Input: -
    Output: - (pytest assertion)
    Additional info: -
    """
    reach = []
    for width in (0.0, 2.0):
        field = small_area_field(width)
        role = ROLES['K'](field, RULES)
        ball = Player(field, 'red', 'red_1', [], [], 'K', RULES).world.ball
        ball.x, ball.y = -2.6, 2.0
        reach.append(role.line_point(ball)[1])
    assert abs(reach[0] - 0.5) < 1e-6
    assert abs(reach[1] - 0.9) < 1e-6


def test_z_is_unchanged_and_z2_shoots():
    """
    Summary: Only Z2 has the stronger push.
    Input: -
    Output: - (pytest assertion)
    Additional info: -
    """
    assert ROLES['Z'](Field(), {}).push_boost == 1.0
    assert ROLES['Z2'](Field(), {}).push_boost > 1.0


def test_hidden_ball_holds_the_line_without_clearing_or_shot_prediction():
    """
    Summary: Ball not seen for more than KEEPER_BALL_TIMEOUT: stay on the line at the last
             seen ball, do not clear, do not follow an old ball speed.
    Input: -
    Output: - (pytest assertion)
    Additional info: the ball rolls at our goal and into our area, then its marker is hidden.
    """
    field = small_area_field()
    player = Player(field, 'red', 'red_1', ['red_2'], ['blue_1'], 'K', RULES)
    x, y, heading = -2.7, 0.0, 1.5708
    modes = []
    for step in range(200):
        time = 0.02 * step
        player.on_pose('red_1', x, y, heading, time)
        if time < 1.0:
            player.on_pose('ball', -1.6 - time, 0.3 + 0.1 * time, 0.0, time)   # last seen at (-2.6, 0.4)
        (left, right), status = player.tick(time, 0.02)
        modes.append(status['mode'])
        speed, turn = 0.018 * (left + right), 0.036 * (right - left) / 0.26
        x += 0.02 * speed * math.cos(heading)
        y += 0.02 * speed * math.sin(heading)
        heading += 0.02 * turn
    assert modes[40] == 'keeper_line'
    assert set(modes[80:]) == {'keeper_no_ball'}            # 0.5 s after the last ball: no keeper_clear
    # on the line, between the last seen ball (-2.6, 0.4) and the goal centre: y = 0.4 * 0.3 / 0.4
    assert abs(x + 2.7) < 0.1 and abs(y - 0.3) < 0.05
    assert abs(left) + abs(right) < 0.5                     # and standing there
