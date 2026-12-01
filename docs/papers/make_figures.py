#!/usr/bin/env python3
"""Draws the SVG figures of the paper explainers in docs/papers/img (no dependencies).

    python3 docs/papers/make_figures.py

Diagrams are redrawn from the papers' descriptions. Chart values are the papers' published
numbers (and, where noted, what bagbridge_eval reproduces from the raw recordings).
"""

import math
import os

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'img')

# Reference palette (categorical slots 1-3), validated for CVD separation; text inks separate.
BLUE, ORANGE, AQUA = '#257de0', '#f47230', '#00b894'
INK, INK2, GRID, SURFACE = '#191919', '#666666', '#e6e6e6', '#ffffff'
# Diagram fills: modules written for the framework vs. standard ROS modules (as in the paper).
OWN_FILL, OWN_EDGE = '#e3effc', '#2370cd'
ROS_FILL, ROS_EDGE = '#fdf3d8', '#d28e05'
FONT = "font-family='Helvetica, Arial, sans-serif'"


def svg(name, w, h, body, title):
    # An explicit surface, so the figure reads the same in GitHub's light and dark themes.
    doc = (f"<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 {w} {h}' width='{w}' height='{h}' "
           f"role='img' aria-label='{title}' {FONT}>\n<title>{title}</title>\n"
           "<defs><marker id='arr' viewBox='0 0 10 10' refX='9' refY='5' markerWidth='7' markerHeight='7' "
           f"orient='auto-start-reverse'><path d='M0,0 L10,5 L0,10 z' fill='{INK2}'/></marker>"
           "<marker id='arrb' viewBox='0 0 10 10' refX='9' refY='5' markerWidth='7' markerHeight='7' "
           f"orient='auto-start-reverse'><path d='M0,0 L10,5 L0,10 z' fill='{BLUE}'/></marker>"
           "<marker id='arro' viewBox='0 0 10 10' refX='9' refY='5' markerWidth='7' markerHeight='7' "
           f"orient='auto-start-reverse'><path d='M0,0 L10,5 L0,10 z' fill='{ORANGE}'/></marker>"
           "<marker id='arrk' viewBox='0 0 10 10' refX='9' refY='5' markerWidth='7' markerHeight='7' "
           f"orient='auto-start-reverse'><path d='M0,0 L10,5 L0,10 z' fill='{INK}'/></marker></defs>\n"
           f"<rect width='{w}' height='{h}' rx='12' fill='{SURFACE}'/>\n{body}\n</svg>\n")
    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(OUT, name), 'w') as f:
        f.write(doc)


def text(x, y, s, size=13, color=INK, anchor='start', weight='normal', italic=False, halo=False):
    style = " font-style='italic'" if italic else ''
    if halo:  # keeps a label legible where a reference line runs through it
        style += f" stroke='{SURFACE}' stroke-width='4' paint-order='stroke'"
    s = str(s).replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')
    return (f"<text x='{x}' y='{y}' font-size='{size}' fill='{color}' text-anchor='{anchor}' "
            f"font-weight='{weight}'{style}>{s}</text>")


def box(x, y, w, h, label, fill=OWN_FILL, edge=OWN_EDGE, size=13, sub=None):
    out = f"<rect x='{x}' y='{y}' width='{w}' height='{h}' rx='8' fill='{fill}' stroke='{edge}' stroke-width='1.5'/>"
    cy = y + h / 2 + (size * 0.35 if sub is None else -2)
    out += text(x + w / 2, cy, label, size, INK, 'middle')
    if sub:
        out += text(x + w / 2, cy + 16, sub, 11, INK2, 'middle')
    return out


def arrow(x1, y1, x2, y2, color=INK2, dash=False, width=1.6, marker='arr'):
    d = " stroke-dasharray='5 4'" if dash else ''
    return (f"<line x1='{x1}' y1='{y1}' x2='{x2}' y2='{y2}' stroke='{color}' stroke-width='{width}'{d} "
            f"marker-end='url(#{marker})'/>")


def path(d, color, width=2.5, dash=False, marker=None):
    extra = " stroke-dasharray='7 5'" if dash else ''
    if marker:
        extra += f" marker-end='url(#{marker})'"
    return f"<path d='{d}' fill='none' stroke='{color}' stroke-width='{width}' stroke-linecap='round'{extra}/>"


def circle(cx, cy, r, fill, edge='none', opacity=1.0, width=1.5, dash=False):
    d = " stroke-dasharray='4 3'" if dash else ''
    return (f"<circle cx='{cx}' cy='{cy}' r='{r}' fill='{fill}' fill-opacity='{opacity}' stroke='{edge}' "
            f"stroke-width='{width}'{d}/>")


def person(x, y, r=9):
    return circle(x, y, r, '#555555', SURFACE, width=2)


def robot(x, y, heading=0.0, r=13):
    hx, hy = x + r * math.cos(heading), y - r * math.sin(heading)
    return (circle(x, y, r, '#f2c14e', INK, width=1.5) +
            f"<line x1='{x}' y1='{y}' x2='{hx:.1f}' y2='{hy:.1f}' stroke='{INK}' stroke-width='2'/>")


def legend(x, y, items):
    """items: (kind, color, label); kind 'bar', 'line' or 'dash'."""
    out, cx = '', x
    for kind, color, label in items:
        if kind == 'bar':
            out += f"<rect x='{cx}' y='{y - 10}' width='12' height='12' rx='3' fill='{color}'/>"
        else:
            out += path(f'M{cx},{y - 4} h18', color, 2.5, dash=(kind == 'dash'))
        out += text(cx + 22, y, label, 12, INK)
        cx += 22 + 7.2 * len(label) + 22
    return out


# ------------------------------------------------------------------------------------------------
# ICINCO 2020: An Integrated Object Detection and Tracking Framework for Mobile Robots
# ------------------------------------------------------------------------------------------------

def tracking_pipeline():
    b = ''
    cols = [(20, 'Image capture'), (205, 'Image distribution'), (380, 'Detection'),
            (560, 'Frame unification'), (770, 'Tracking')]
    for x, label in cols:
        b += text(x + 75, 262, label, 13, INK, 'middle', 'bold')
    drivers = [('RGB-D driver 1', 40), ('RGB-D driver 2', 100), ('RGB-D driver M', 180)]
    for label, y in drivers:
        b += box(20, y, 150, 40, label, ROS_FILL, ROS_EDGE)
        b += arrow(170, y + 20, 213, y + 20)
    b += text(95, 160, '⋮', 18, INK2, 'middle')
    b += box(215, 30, 140, 200, '', OWN_FILL, OWN_EDGE)
    b += text(285, 215, 'Camera gate', 13, INK, 'middle')
    dets = [('Detector 1', 40), ('Detector 2', 100), ('Detector N', 180)]
    routes = [(60, 60), (60, 120), (120, 60), (200, 200), (120, 200)]
    for y1, y2 in routes:
        b += arrow(225, y1, 383, y2, OWN_EDGE, dash=True, width=1.2)
    for label, y in dets:
        b += box(385, y, 140, 40, label)
    b += text(455, 160, '⋮', 18, INK2, 'middle')
    for _, y in dets:
        b += path(f'M525,{y + 20} C545,{y + 20} 545,120 565,120', INK2, 1.6)
    b += arrow(563, 120, 568, 120)
    b += box(570, 95, 150, 50, 'Map frame', sub='transformer')
    b += box(570, 180, 150, 40, 'Localizer', ROS_FILL, ROS_EDGE)
    b += arrow(645, 180, 645, 147)
    b += arrow(720, 120, 778, 120)
    b += box(780, 95, 160, 50, 'Global tracker', sub='DeepSORT in 3D')
    b += f"<rect x='20' y='282' width='14' height='14' rx='3' fill='{OWN_FILL}' stroke='{OWN_EDGE}'/>"
    b += text(42, 293, 'written for the framework', 12)
    b += f"<rect x='240' y='282' width='14' height='14' rx='3' fill='{ROS_FILL}' stroke='{ROS_EDGE}'/>"
    b += text(262, 293, 'standard ROS module', 12)
    svg('tracking_pipeline.svg', 960, 310, b, 'Tracking framework: M RGB-D cameras, a camera gate, N detectors, '
        'a map frame transformer using localisation, and one global tracker')


def tracking_mapframe():
    b = text(20, 30, 'Tracking in the image', 15, INK, 'start', 'bold')
    b += text(500, 30, 'Tracking in the map frame', 15, INK, 'start', 'bold')
    # Left: the same person at two pixel positions after the robot turns, and a camera handover.
    for i, (u, lab) in enumerate([(150, 't₁'), (70, 't₂: robot turned')]):
        x0 = 20 + i * 225
        b += f"<rect x='{x0}' y='50' width='205' height='120' rx='6' fill='#f4f4f4' stroke='{GRID}'/>"
        b += f"<rect x='{x0 + u - 15}' y='70' width='30' height='85' fill='none' stroke='{BLUE}' stroke-width='2'/>"
        b += circle(x0 + u, 85, 8, '#777777') + f"<rect x='{x0 + u - 8}' y='95' width='16' height='45' rx='4' fill='#777777'/>"
        b += text(x0 + 6, 188, lab, 12, INK2)
    b += text(20, 215, 'The person stands still, but the box jumps: the robot’s own', 12, INK)
    b += text(20, 231, 'motion looks like the person’s motion.', 12, INK)
    b += text(20, 258, 'Front camera → back camera: pixel coordinates of two', 12, INK)
    b += text(20, 274, 'cameras cannot be compared, so the identity is lost.', 12, INK)
    # Right: top-down map, robot at two poses, person at one fixed map position.
    b += f"<rect x='500' y='50' width='440' height='190' rx='6' fill='#f4f4f4' stroke='{GRID}'/>"
    for x in range(520, 940, 40):
        b += f"<line x1='{x}' y1='50' x2='{x}' y2='240' stroke='{GRID}'/>"
    b += robot(600, 170, 0.6) + text(600, 200, 'r(t₁)', 12, INK2, 'middle')
    b += robot(700, 180, 1.4) + text(700, 210, 'r(t₂)', 12, INK2, 'middle')
    b += path('M600,170 C640,175 670,180 700,180', INK2, 1.5, dash=True)
    b += person(800, 100) + text(815, 104, 'same map position', 12, INK) + text(815, 120, 'at t₁ and t₂', 12, INK)
    b += arrow(615, 160, 785, 104, BLUE, dash=True, width=1.2, marker='arrb')
    b += arrow(712, 168, 790, 110, BLUE, dash=True, width=1.2, marker='arrb')
    b += text(500, 258, 'Every detection is transformed into the map with the robot’s localisation.', 12, INK)
    b += text(500, 274, 'A static person stays put, and any number of cameras share one tracker.', 12, INK)
    svg('tracking_mapframe.svg', 960, 290, b, 'Why track in the map frame: image coordinates change when the robot '
        'turns or the person changes camera; map coordinates do not')


def tracking_detection():
    b = ''
    steps = [
        ('1  Detect', 'CenterNet on the colour', 'image: class + box', '(pose model: keypoints)'),
        ('2  Depth', 'median depth in a small', 'square at the box centre', ''),
        ('3  Back-project', 'pixel + depth + camera', 'intrinsics → 3D point', 'in the camera frame'),
        ('4  To the map', 'TF from localisation:', 'camera → base → map', ''),
        ('5  Track', 'DeepSORT: Kalman filter', 'on the 3D map position,', 'appearance from the crop'),
    ]
    for i, (title, l1, l2, l3) in enumerate(steps):
        x = 20 + i * 188
        b += f"<rect x='{x}' y='20' width='168' height='118' rx='8' fill='{OWN_FILL}' stroke='{OWN_EDGE}' stroke-width='1.5'/>"
        b += text(x + 12, 45, title, 14, INK, 'start', 'bold')
        for j, line in enumerate((l1, l2, l3)):
            b += text(x + 12, 70 + 18 * j, line, 11.5, INK)
        if i < 4:
            b += arrow(x + 168, 79, x + 186, 79)
    # Illustration of steps 1-2 and of the torso direction.
    b += f"<rect x='40' y='165' width='150' height='110' rx='6' fill='#f4f4f4' stroke='{GRID}'/>"
    b += f"<rect x='90' y='175' width='50' height='92' fill='none' stroke='{BLUE}' stroke-width='2'/>"
    b += circle(115, 190, 9, '#888888') + "<rect x='105' y='201' width='20' height='55' rx='5' fill='#888888'/>"
    b += f"<rect x='108' y='214' width='14' height='14' fill='{ORANGE}' fill-opacity='0.85'/>"
    b += text(200, 205, 'depth = median of the', 12, INK) + text(200, 221, 'pixels in the centre', 12, INK)
    b += text(200, 237, 'square (robust to', 12, INK) + text(200, 253, 'background pixels)', 12, INK)
    b += f"<rect x='420' y='165' width='150' height='110' rx='6' fill='#f4f4f4' stroke='{GRID}'/>"
    b += circle(470, 230, 6, INK) + circle(520, 230, 6, INK)
    b += f"<line x1='470' y1='230' x2='520' y2='230' stroke='{INK}' stroke-width='2'/>"
    b += text(495, 250, 'shoulders', 11, INK2, 'middle')
    b += arrow(495, 230, 495, 183, ORANGE, width=2.2, marker='arro')
    b += text(580, 205, 'Pose detector only: the torso', 12, INK)
    b += text(580, 221, 'faces along the normal of the', 12, INK)
    b += text(580, 237, 'shoulder line (keypoints', 12, INK)
    b += text(580, 253, 'projected to 3D).', 12, INK)
    svg('tracking_detection.svg', 960, 290, b, 'From a colour and depth image to a tracked 3D position in the map')


def tracking_mota():
    # Table 1 of the paper (reproduced exactly by bagbridge_eval --legacy) and the same data with a
    # 1 m matching gate (bagbridge_eval --max-distance 1.0).
    rows = [('BBox-ResNet-18', 0.740, 0.346), ('BBox-DLA-34', 0.725, 0.342), ('Pose-DLA-34', 0.742, 0.397)]
    x0, y0, w, h = 170, 50, 700, 200
    b = legend(x0, 30, [('bar', BLUE, 'as published (no matching gate)'), ('bar', ORANGE, 'with a 1 m matching gate')])
    for i in range(6):
        v = i * 0.2
        x = x0 + v * w
        b += f"<line x1='{x}' y1='{y0}' x2='{x}' y2='{y0 + h}' stroke='{GRID}'/>"
        b += text(x, y0 + h + 18, f'{v:.1f}', 11, INK2, 'middle')
    b += text(x0 + w / 2, y0 + h + 38, 'MOTA (higher is better)', 12, INK2, 'middle')
    for i, (name, pub, gated) in enumerate(rows):
        y = y0 + 12 + i * 64
        b += text(x0 - 10, y + 24, name, 13, INK, 'end')
        for j, (v, color) in enumerate(((pub, BLUE), (gated, ORANGE))):
            yy = y + j * 22
            b += f"<rect x='{x0}' y='{yy}' width='{v * w:.1f}' height='18' rx='4' fill='{color}'/>"
            b += text(x0 + v * w + 6, yy + 14, f'{v:.3f}', 12, INK)
    b += f"<line x1='{x0}' y1='{y0}' x2='{x0}' y2='{y0 + h}' stroke='{INK2}'/>"
    svg('tracking_mota.svg', 920, 300, b, 'MOTA per detector, as published and with a 1 metre matching gate')


def tracking_runtime():
    # Table 2 of the paper: Jetson AGX Xavier, Hz by number of cameras.
    series = [('BBox-ResNet-18', BLUE, [13.3, 11.5, 7.9, 5.9]),
              ('BBox-DLA-34', ORANGE, [11.6, 9.2, 6.3, 4.8]),
              ('Pose-DLA-34', AQUA, [7.5, 5.1, 3.3, 2.6])]
    x0, y0, w, h, vmax = 70, 50, 600, 220, 14

    def px(i):
        return x0 + i * w / 3

    def py(v):
        return y0 + h - v / vmax * h

    b = legend(x0, 30, [('line', c, n) for n, c, _ in series])
    for v in range(0, 15, 2):
        b += f"<line x1='{x0}' y1='{py(v)}' x2='{x0 + w}' y2='{py(v)}' stroke='{GRID}'/>"
        b += text(x0 - 8, py(v) + 4, str(v), 11, INK2, 'end')
    for i in range(4):
        b += text(px(i), y0 + h + 18, str(i + 1), 11, INK2, 'middle')
    b += text(x0 + w / 2, y0 + h + 38, 'cameras (M)', 12, INK2, 'middle')
    b += text(18, y0 - 8, 'Hz', 12, INK2)
    for name, color, vals in series:
        pts = ' '.join(f'{px(i):.1f},{py(v):.1f}' for i, v in enumerate(vals))
        b += f"<polyline points='{pts}' fill='none' stroke='{color}' stroke-width='2'/>"
        for i, v in enumerate(vals):
            b += circle(px(i), py(v), 4.5, color, SURFACE, width=2)
        b += text(px(3) + 10, py(vals[3]) + 4, f'{name} {vals[3]} Hz', 12, INK)
    svg('tracking_runtime.svg', 900, 320, b, 'Tracking rate on a Jetson AGX Xavier by number of cameras')


# ------------------------------------------------------------------------------------------------
# ICINCO 2021: Context-aware Social Robot Navigation (CASN)
# ------------------------------------------------------------------------------------------------

INTIMATE, PERSONAL, SOCIAL = '#ec4647', '#ee7fac', '#84b9f3'


def casn_spaces():
    b = text(20, 30, '(a) Hall’s personal space', 15, INK, 'start', 'bold')
    b += text(500, 30, '(b) Kendon’s F-formation', 15, INK, 'start', 'bold')
    cx, cy = 190, 175
    b += circle(cx, cy, 125, SOCIAL, opacity=0.35) + circle(cx, cy, 82, PERSONAL, opacity=0.45)
    b += circle(cx, cy, 31, INTIMATE, opacity=0.5) + person(cx, cy)
    b += arrow(cx, cy, cx + 31, cy - 1, INK) + text(cx + 6, cy + 20, '0.45 m', 11, INK)
    b += arrow(cx, cy, cx - 58, cy - 58, INK) + text(cx - 66, cy - 66, '1.2 m', 11, INK, 'end')
    for y, color, label in ((90, INTIMATE, 'intimate: < 0.45 m'), (115, PERSONAL, 'personal: < 1.2 m'),
                            (140, SOCIAL, 'social: interaction with acquaintances')):
        b += f"<rect x='330' y='{y - 10}' width='12' height='12' rx='3' fill='{color}'/>" + text(348, y, label, 12)
    b += text(330, 190, 'CASN puts costs on the', 12, INK2) + text(330, 206, 'intimate and personal', 12, INK2)
    b += text(330, 222, 'spaces of each person.', 12, INK2)
    gx, gy = 700, 175
    b += circle(gx, gy, 110, SOCIAL, opacity=0.3) + circle(gx, gy, 62, PERSONAL, opacity=0.5)
    for ang in (90, 210, 330):
        a = math.radians(ang)
        px_, py_ = gx + 86 * math.cos(a), gy - 86 * math.sin(a)
        b += person(px_, py_) + arrow(px_, py_, gx + 50 * math.cos(a), gy - 50 * math.sin(a), INK)
    b += text(gx, gy + 4, 'o-space', 12, INK, 'middle')
    b += text(gx + 75, gy + 100, 'p-space', 12, INK)
    b += text(500, 318, 'People facing a shared focus form a group. The o-space between them is', 12, INK2)
    b += text(500, 334, 'reserved for the interaction; walking through it interrupts.', 12, INK2)
    svg('casn_spaces.svg', 960, 350, b, 'Social space theory: Hall’s intimate, personal and social spaces, '
        'and the o-space and p-space of a group')


def casn_cost():
    x0, y0, w, h = 80, 50, 560, 220

    def px(d):
        return x0 + d / 2.5 * w

    def py(c):
        return y0 + h - c * h

    b = legend(x0, 30, [('line', BLUE, 'CASN: constant cost per space, eq. (7)'),
                        ('dash', ORANGE, 'SNL: Gaussian with cutoff')])
    for d in (0, 0.5, 1.0, 1.5, 2.0, 2.5):
        b += f"<line x1='{px(d)}' y1='{y0}' x2='{px(d)}' y2='{y0 + h}' stroke='{GRID}'/>"
        b += text(px(d), y0 + h + 18, f'{d:g}', 11, INK2, 'middle')
    b += text(x0 + w / 2, y0 + h + 38, 'distance from the person (m)', 12, INK2, 'middle')
    b += text(x0 - 10, y0 + 4, 'high', 11, INK2, 'end') + text(x0 - 10, y0 + h, '0', 11, INK2, 'end')
    b += text(30, y0 + h / 2, 'cost', 12, INK2, 'middle')
    for d, label in ((0.45, 'intimate'), (1.2, 'personal')):
        b += f"<line x1='{px(d)}' y1='{y0}' x2='{px(d)}' y2='{y0 + h}' stroke='{INK2}' stroke-dasharray='3 3'/>"
        b += text(px(d) + 4, y0 + 12, f'{label} {d} m', 11, INK2)
    casn = f'M{px(0)},{py(0.95)} H{px(0.45)} V{py(0.55)} H{px(1.2)} V{py(0)} H{px(2.5)}'
    b += path(casn, BLUE, 2.5)
    sigma = 0.6
    pts = []
    for i in range(0, 101):
        d = 1.2 * i / 100
        pts.append(f'{px(d):.1f},{py(0.95 * math.exp(-d * d / (2 * sigma * sigma))):.1f}')
    b += f"<polyline points='{' '.join(pts)}' fill='none' stroke='{ORANGE}' stroke-width='2.5' stroke-dasharray='7 5'/>"
    b += path(f'M{px(1.2)},{py(0.95 * math.exp(-1.44 / 0.72))} V{py(0)} H{px(2.5)}', ORANGE, 2.5, dash=True)
    b += text(x0 + w + 20, y0 + 60, 'Within a space the', 12, INK) + text(x0 + w + 20, y0 + 76, 'cost is flat: no gradient', 12, INK)
    b += text(x0 + w + 20, y0 + 92, 'invites the planner to cut', 12, INK) + text(x0 + w + 20, y0 + 108, 'closer to the person.', 12, INK)
    b += text(x0 + w + 20, y0 + 140, 'Shapes are illustrative;', 11, INK2, italic=True)
    b += text(x0 + w + 20, y0 + 155, 'the radii are the paper’s.', 11, INK2, italic=True)
    svg('casn_cost.svg', 860, 320, b, 'Cost around a static person: CASN step function versus the SNL Gaussian')


def casn_scenarios():
    W, H = 225, 250
    b = ''
    titles = ['1  Static person', '2  Static group', '3  Direct collision', '4  Orthogonal collision']
    for i, t in enumerate(titles):
        x = 15 + i * (W + 10)
        b += f"<rect x='{x}' y='15' width='{W}' height='{H}' rx='8' fill='#f6f6f6' stroke='{GRID}'/>"
        b += text(x + 12, 38, t, 14, INK, 'start', 'bold')
    # 1: person on the path; CASN goes round the personal space.
    x = 15
    b += circle(x + 120, 140, 45, PERSONAL, opacity=0.5) + circle(x + 120, 140, 17, INTIMATE, opacity=0.6) + person(x + 120, 140)
    b += path(f'M{x + 20},150 C{x + 70},150 {x + 70},80 {x + 120},80 S{x + 170},150 {x + 210},150', BLUE, 2.5, marker='arrb')
    b += path(f'M{x + 20},160 C{x + 70},160 {x + 80},100 {x + 120},98 S{x + 170},160 {x + 210},160', ORANGE, 2.2, dash=True)
    b += robot(x + 22, 150) + text(x + 12, 230, 'v ≈ 0 → context “standing”', 11, INK2)
    b += text(x + 12, 246, 'cost on intimate + personal space', 11, INK2)
    # 2: group; CASN avoids the o-space, SNL drives between them.
    x = 15 + W + 10
    b += circle(x + 120, 140, 42, SOCIAL, opacity=0.55) + text(x + 120, 144, 'o-space', 10, INK, 'middle')
    b += person(x + 120, 92) + person(x + 120, 188)
    b += path(f'M{x + 20},140 C{x + 60},140 {x + 60},70 {x + 120},62 S{x + 180},140 {x + 210},140', BLUE, 2.5, marker='arrb')
    b += path(f'M{x + 20},146 H{x + 210}', ORANGE, 2.2, dash=True)
    b += robot(x + 22, 143) + text(x + 12, 230, 'people facing each other', 11, INK2)
    b += text(x + 12, 246, '→ group; cost on its o-space', 11, INK2)
    # 3: direct collision. v is the vector from the robot r to the person h (as in the paper); the
    # cost goes on the predicted collision point h_hat between them.
    x = 15 + 2 * (W + 10)
    b += robot(x + 30, 140) + person(x + 195, 140) + arrow(x + 185, 140, x + 160, 140, INK, width=2, marker='arrk')
    b += circle(x + 112, 140, 30, PERSONAL, opacity=0.5) + circle(x + 112, 140, 4, INK)
    b += text(x + 112, 186, 'ĥ = h − p·v', 12, INK, 'middle')
    b += path(f'M{x + 44},140 C{x + 70},140 {x + 80},92 {x + 112},92 S{x + 160},96 {x + 200},96', BLUE, 2.5, marker='arrb')
    b += text(x + 12, 60, 'v: vector from robot r to person h', 11, INK2)
    b += text(x + 12, 216, 'p is set from the person’s speed;', 11, INK2)
    b += text(x + 12, 231, 'ĥ is frozen once |ĥ − r| < 2 m', 11, INK2)
    b += text(x + 12, 246, 'so the robot commits to its path', 11, INK2)
    # 4: orthogonal. h_hat at 0.8 v_x ahead of the robot, shifted along -v_y (away from the person's
    # side), so the robot passes on the person's side, behind them. SNL plans in front (Fig. 5d).
    x = 15 + 3 * (W + 10)
    b += robot(x + 30, 140) + person(x + 150, 205) + arrow(x + 150, 195, x + 150, 172, INK, width=2, marker='arrk')
    b += circle(x + 126, 108, 28, PERSONAL, opacity=0.5) + circle(x + 126, 108, 4, INK)
    b += text(x + 120, 100, 'ĥ', 13, INK, 'end')
    b += path(f'M{x + 44},140 C{x + 85},140 {x + 100},168 {x + 126},168 S{x + 185},140 {x + 210},140', BLUE, 2.5, marker='arrb')
    b += path(f'M{x + 44},146 C{x + 85},146 {x + 95},62 {x + 140},62 S{x + 200},146 {x + 212},146', ORANGE, 2.2, dash=True)
    b += text(x + 12, 216, 'ĥ at 0.8·vₓ ahead, shifted along', 11, INK2)
    b += text(x + 12, 231, '−v_y: the robot passes behind', 11, INK2)
    b += text(x + 12, 246, 'the person; SNL plans in front', 11, INK2)
    b += legend(20, 292, [('line', BLUE, 'CASN path'), ('dash', ORANGE, 'SNL path'),
                          ('bar', PERSONAL, 'cost region')])
    b += robot(400, 288, r=8) + text(414, 292, 'robot', 12) + person(470, 288, r=7) + text(483, 292, 'person', 12)
    svg('casn_scenarios.svg', 960, 305, b, 'The four test scenarios and where CASN places the cost; schematic paths '
        'for CASN and SNL')


def casn_results():
    # Tables 1-3 of the paper: mean minimum distance and personal-space intrusions (trials).
    rows = [('Static person', 1.29, 1.25, '4/30', '14/30'), ('Static group', 1.39, 0.76, '0/10', '10/10'),
            ('Direct collision', 1.11, 0.84, '16/29', '33/33'), ('Orthogonal', 1.70, 0.99, '0/15', '12/15')]
    x0, y0, w, h, vmax = 90, 70, 720, 230, 2.0

    def py(v):
        return y0 + h - v / vmax * h

    b = legend(x0, 28, [('bar', BLUE, 'CASN'), ('bar', ORANGE, 'SNL (social_navigation_layers)')])
    for v, label in ((1.2, 'personal space 1.2 m'), (0.45, 'intimate space 0.45 m')):
        b += f"<line x1='{x0}' y1='{py(v)}' x2='{x0 + w}' y2='{py(v)}' stroke='{INK}' stroke-dasharray='5 4'/>"
        b += text(x0 + w + 6, py(v) + 4, label, 11, INK)
    for v in (0, 0.5, 1.0, 1.5, 2.0):
        b += f"<line x1='{x0}' y1='{py(v)}' x2='{x0 + w}' y2='{py(v)}' stroke='{GRID}'/>"
        b += text(x0 - 8, py(v) + 4, f'{v:.1f}', 11, INK2, 'end')
    b += text(22, y0 - 14, 'mean closest approach (m)', 12, INK2)
    gw = w / 4
    for i, (name, casn, snl, ic, isn) in enumerate(rows):
        gx = x0 + i * gw + gw / 2
        for j, (v, color) in enumerate(((casn, BLUE), (snl, ORANGE))):
            bx = gx - 46 + j * 48
            b += f"<rect x='{bx}' y='{py(v):.1f}' width='44' height='{py(0) - py(v):.1f}' rx='4' fill='{color}'/>"
            b += f"<rect x='{bx}' y='{py(v) + 4:.1f}' width='44' height='{py(0) - py(v) - 4:.1f}' fill='{color}'/>"
            b += text(bx + 22, py(v) - 6, f'{v:.2f}', 12, INK, 'middle', halo=True)
        b += text(gx, py(0) + 20, name, 13, INK, 'middle')
        b += text(gx, py(0) + 38, f'intrusions {ic} vs {isn}', 11, INK2, 'middle')
    svg('casn_results.svg', 960, 340, b, 'Mean closest approach and personal-space intrusions per scenario, '
        'CASN versus SNL')


if __name__ == '__main__':
    for fn in (tracking_pipeline, tracking_mapframe, tracking_detection, tracking_mota, tracking_runtime,
               casn_spaces, casn_cost, casn_scenarios, casn_results):
        fn()
    print('wrote', len(os.listdir(OUT)), 'figures to', OUT)
