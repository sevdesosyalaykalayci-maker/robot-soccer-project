"""
Date: 16.12.2026
Developed by: Tim Bendele
Project: EE 451 Term Project 2026, phase one - a three-robot soccer team for the
         robocup_sim simulation (ROS 2 package robocup_team)
Summary: TEST TOOL, not part of our strategy. Draws a top view of a sim2d match into an
         mp4 video or a png picture (needs cairocffi and ffmpeg).
"""
import math
import subprocess

import cairocffi as cairo

S = 110.0               # pixels per metre
W, H = int(7.4 * S) // 2 * 2, int(5.8 * S) // 2 * 2


def _xy(x, y):
    """
    Summary: Field point -> picture pixel.
    Input: x, y in m
    Output: (pixel x, pixel y)
    Additional info: -
    """
    return W / 2 + x * S, H / 2 - y * S + 0.2 * S


def _field(ctx):
    """
    Summary: Draws the field.
    Input: cairo context
    Output: -
    Additional info: -
    """
    ctx.set_source_rgb(0.42, 0.42, 0.44)
    ctx.paint()
    pts = [(3.0, -1.8), (3.0, 1.8), (2.3, 2.5), (-2.3, 2.5), (-3.0, 1.8), (-3.0, -1.8),
           (-2.3, -2.5), (2.3, -2.5)]
    ctx.move_to(*_xy(*pts[0]))
    for p in pts[1:]:
        ctx.line_to(*_xy(*p))
    ctx.close_path()
    ctx.set_source_rgb(0.30, 0.58, 0.32)
    ctx.fill_preserve()
    ctx.set_source_rgb(0.25, 0.25, 0.25)
    ctx.set_line_width(0.1 * S)
    ctx.stroke()
    ctx.set_source_rgb(1, 1, 1)
    ctx.set_line_width(0.02 * S)
    ctx.move_to(*_xy(0, -2.5)); ctx.line_to(*_xy(0, 2.5)); ctx.stroke()
    ctx.arc(*_xy(0, 0), 0.7 * S, 0, 2 * math.pi); ctx.stroke()
    for sx in (-1, 1):
        x0, y0 = _xy(sx * 3.0, 1.0)
        x1, y1 = _xy(sx * 2.0, -1.0)
        ctx.rectangle(min(x0, x1), min(y0, y1), abs(x1 - x0), abs(y1 - y0)); ctx.stroke()
        gx0, gy0 = _xy(sx * 3.0, 0.6)
        gx1, gy1 = _xy(sx * 3.445, -0.6)
        ctx.set_source_rgba(1, 1, 1, 0.35)
        ctx.rectangle(min(gx0, gx1), min(gy0, gy1), abs(gx1 - gx0), abs(gy1 - gy0)); ctx.fill()
        ctx.set_source_rgb(1, 1, 1)


def _frame(ctx, fr):
    """
    Summary: Draws one frame: field, robots with their modes, ball, score and time.
    Input: cairo context, frame dict
    Output: -
    Additional info: -
    """
    _field(ctx)
    for n, (x, y, th, active) in fr['robots'].items():
        if not active:
            continue
        cx, cy = _xy(x, y)
        ctx.new_path()
        ctx.arc(cx, cy, 0.165 * S, 0, 2 * math.pi)
        ctx.set_source_rgb(*((0.85, 0.12, 0.12) if n.startswith('red') else (0.12, 0.25, 0.85)))
        ctx.fill_preserve()
        ctx.set_source_rgb(0.95, 0.95, 0.95)
        ctx.set_line_width(2)
        ctx.stroke()
        ctx.move_to(cx, cy)
        ctx.line_to(cx + 0.165 * S * math.cos(th), cy - 0.165 * S * math.sin(th))
        ctx.set_line_width(3)
        ctx.stroke()
        ctx.set_font_size(12)
        label = n.replace('red_', 'R').replace('blue_', 'B')
        mode = fr['modes'].get(n, '')
        if mode:
            label += ' ' + mode
        ctx.move_to(cx - 0.17 * S, cy - 0.2 * S)
        ctx.set_source_rgb(1, 1, 1)
        ctx.show_text(label)
    bx, by = _xy(*fr['ball'])
    ctx.new_path()
    ctx.arc(bx, by, 0.05 * S, 0, 2 * math.pi)
    ctx.set_source_rgb(1.0, 0.5, 0.0)
    ctx.fill()
    ctx.set_source_rgb(1, 1, 1)
    ctx.set_font_size(20)
    ctx.move_to(12, 26)
    t = fr['t']
    ctx.show_text('red %d : %d blue    %d:%04.1f' % (fr['score'][0], fr['score'][1], t // 60, t % 60))


def render_video(frames, path, fps=10):
    """
    Summary: Writes an mp4 video of the recorded frames (needs ffmpeg).
    Input: frames, output path, fps
    Output: -
    Additional info: -
    """
    surf = cairo.ImageSurface(cairo.FORMAT_RGB24, W, H)
    ctx = cairo.Context(surf)
    ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgra',
                           '-s', f'{W}x{H}', '-r', str(fps), '-i', '-', '-c:v', 'libx264',
                           '-preset', 'veryfast', '-crf', '26', '-pix_fmt', 'yuv420p', path],
                          stdin=subprocess.PIPE)
    for fr in frames:
        _frame(ctx, fr)
        surf.flush()
        ff.stdin.write(bytes(surf.get_data()))
    ff.stdin.close()
    ff.wait()


def render_png(frame, path):
    """
    Summary: Writes one frame as a png picture.
    Input: frame, output path
    Output: -
    Additional info: -
    """
    surf = cairo.ImageSurface(cairo.FORMAT_RGB24, W, H)
    ctx = cairo.Context(surf)
    _frame(ctx, frame)
    surf.write_to_png(path)
