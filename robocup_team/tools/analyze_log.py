#!/usr/bin/env python3
"""
Date: 21.12.2026
Developed by: Tim Bendele
Project: EE 451 Term Project 2026, phase two - a three-robot soccer team on the
         real robots (ROS 2 package robocup_team)
Summary: Summarises debug logs of the player node (~/robocup_logs/*.csv,
         written when debug_log is true in config/real_robot.yaml).
         For every file it prints:
           - duration and decisions per second,
           - how often each mode and each safety reason occurred,
           - camera data pauses (pose_age > 0.25 s) per minute, the longest,
           - "blind" decisions with hard turning (turn command > 1 rad/s),
           - the number of ball candidates (should be 1),
           - which other robots were seen and where (first and last position),
           - while pushing: how far the ball sits off the robot's axis.
  Usage (no ROS needed, plain Python 3):
    python3 analyze_log.py ~/robocup_logs/*.csv
  Columns of a log line: time, pose_age, me_x, me_y, me_heading_deg, ball_x,
  ball_y, ball_candidates, mode, safety, v_cmd, w_cmd, other_robots
  (positions in the TEAM frame: own goal at -x).
"""
import csv
import math
import sys
from collections import Counter

PAUSE_AGE = 0.25          # s, pose older than this = data pause
HARD_TURN = 1.0           # rad/s


def wrap_degrees(angle):
    """
    Summary: Angle to -180 .. 180 degrees.
    Input: angle in degrees
    Output: angle in degrees
    Additional info: -
    """
    return (angle + 180.0) % 360.0 - 180.0


def analyse(path):
    """
    Summary: Prints the summary of one log file.
    Input: path of the CSV file
    Output: -
    Additional info: -
    """
    with open(path) as log_file:
        rows = list(csv.reader(log_file))[1:]
    if len(rows) < 2:
        print(f'== {path}: empty')
        return
    duration = float(rows[-1][0]) - float(rows[0][0])
    print(f'== {path}: {duration:.0f} s, {len(rows) / max(duration, 1e-3):.0f} decisions/s')
    print('   modes  ', dict(Counter(row[8] for row in rows).most_common(8)))
    print('   safety ', dict(Counter(row[9] or '-' for row in rows).most_common(6)))
    pauses = [float(previous[1]) for previous, row in zip(rows, rows[1:])
              if float(row[1]) < float(previous[1]) and float(previous[1]) > PAUSE_AGE]
    print(f'   data pauses > {PAUSE_AGE} s: {len(pauses) / max(duration, 1e-3) * 60:.0f} per minute, '
          f'longest {max(pauses) if pauses else 0:.1f} s')
    blind_turns = sum(1 for row in rows if 'blind' in row[8] and abs(float(row[11])) > HARD_TURN)
    print(f'   blind decisions with hard turning: {blind_turns}')
    print('   ball candidates', dict(Counter(row[7] for row in rows)))
    seen = {}
    for row in rows:
        for entry in (row[12].split() if len(row) > 12 else []):
            name, x, y = entry.split(':')
            seen.setdefault(name, [(float(x), float(y)), None])[1] = (float(x), float(y))
    for name, (first, last) in seen.items():
        print(f'   {name}: first at ({first[0]:+.2f}, {first[1]:+.2f}), last at ({last[0]:+.2f}, {last[1]:+.2f})')
    offsets = []
    for row in rows:
        if row[8].startswith(('push', 'shoot')) and float(row[1]) < 0.15:
            me_x, me_y, heading = float(row[2]), float(row[3]), float(row[4])
            ball_x, ball_y = float(row[5]), float(row[6])
            if math.hypot(ball_x - me_x, ball_y - me_y) < 0.3:
                offsets.append(abs(wrap_degrees(math.degrees(math.atan2(ball_y - me_y, ball_x - me_x)) - heading)))
    if offsets:
        offsets.sort()
        print(f'   pushing (ball touching): ball off the robot axis median {offsets[len(offsets) // 2]:.0f} deg, '
              f'90 % {offsets[int(0.9 * len(offsets))]:.0f} deg')


def main():
    """
    Summary: Analyses every file given on the command line.
    Input: file names
    Output: -
    Additional info: -
    """
    if len(sys.argv) < 2:
        print(__doc__)
        return
    for path in sys.argv[1:]:
        analyse(path)


if __name__ == '__main__':
    main()
