#!/usr/bin/env python3
"""
Vector Plot Generator for the Keyestudio KS0489 4WD Fuzzy Logic Obstacle Avoidance Robot.
Course: EEE 2420 - Artificial Intelligence and Logic

Generates publication-quality SVG and PNG diagrams matching firmware/include/FuzzyLogicController.h:
  1. images/membership_functions.(svg|png)     - Triangular MFs: Near(0,0,80), Med(20,80,140), Far(80,140,140)
  2. images/flc_speed_response_curve.(svg|png) - Smooth FLC speed/PWM curve vs. Crisp Bang-Bang step
  3. images/system_block_diagram.(svg|png)     - Closed-loop KS0489 4WD hardware & FLC pipeline
"""

import os
import subprocess
from fuzzy_controller import FuzzyLogicController


def create_membership_functions_svg(filepath: str):
    width = 960
    height = 540
    margin_left = 85
    margin_right = 55
    margin_top = 80
    margin_bottom = 76

    plot_width = width - margin_left - margin_right
    plot_height = height - margin_top - margin_bottom

    def x_to_px(d_cm: float) -> float:
        return margin_left + (d_cm / 200.0) * plot_width

    def y_to_px(mu: float) -> float:
        return margin_top + (1.0 - mu) * plot_height

    svg = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" width="{width}" height="{height}">',
        '<defs>',
        '''
      <style>
        .title { font-family: "DejaVu Sans", Arial, sans-serif; font-size: 21px; font-weight: bold; fill: #0f172a; text-anchor: middle; }
        .subtitle { font-family: "DejaVu Sans", Arial, sans-serif; font-size: 12.5px; fill: #475569; text-anchor: middle; }
        .axis-label { font-family: "DejaVu Sans", Arial, sans-serif; font-size: 13.5px; font-weight: bold; fill: #1e293b; }
        .tick-label { font-family: "DejaVu Sans", Arial, sans-serif; font-size: 11.5px; fill: #475569; text-anchor: middle; }
        .y-tick-label { font-family: "DejaVu Sans", Arial, sans-serif; font-size: 11.5px; fill: #475569; text-anchor: end; }
        .legend-text { font-family: "DejaVu Sans", Arial, sans-serif; font-size: 12px; font-weight: bold; fill: #1e293b; }
        .zone-label { font-family: "DejaVu Sans", Arial, sans-serif; font-size: 11px; font-weight: bold; text-anchor: middle; }
        .callout-title { font-family: "DejaVu Sans", Arial, sans-serif; font-size: 11px; font-weight: bold; fill: #1e293b; }
        .callout-body { font-family: "DejaVu Sans", Arial, sans-serif; font-size: 10.5px; }
        .grid-line { stroke: #e2e8f0; stroke-width: 1; stroke-dasharray: 4,4; }
      </style>
      <linearGradient id="nearGrad" x1="0" y1="0" x2="0" y2="1">
        <stop offset="0%" stop-color="#ef4444" stop-opacity="0.28"/>
        <stop offset="100%" stop-color="#ef4444" stop-opacity="0.04"/>
      </linearGradient>
      <linearGradient id="medGrad" x1="0" y1="0" x2="0" y2="1">
        <stop offset="0%" stop-color="#10b981" stop-opacity="0.28"/>
        <stop offset="100%" stop-color="#10b981" stop-opacity="0.04"/>
      </linearGradient>
      <linearGradient id="farGrad" x1="0" y1="0" x2="0" y2="1">
        <stop offset="0%" stop-color="#3b82f6" stop-opacity="0.28"/>
        <stop offset="100%" stop-color="#3b82f6" stop-opacity="0.04"/>
      </linearGradient>
        ''',
        '</defs>',
        f'<rect width="{width}" height="{height}" fill="#ffffff"/>',
        f'<rect x="{margin_left}" y="{margin_top}" width="{plot_width}" height="{plot_height}" fill="#f8fafc" stroke="#cbd5e1" stroke-width="1.2"/>',
        f'<text x="{width/2}" y="32" class="title">Triangular Membership Functions for Obstacle Distance &#956;(d)</text>',
        f'<text x="{width/2}" y="54" class="subtitle">Universe U = [0, 200] cm | Near (0, 0, 80) | Medium (20, 80, 140) | Far (80, 140, 140) | Stop d &#8804; 20 cm</text>',
    ]

    # Shaded operational zones
    stop_w = x_to_px(20) - x_to_px(0)
    svg.append(f'<rect x="{x_to_px(0):.1f}" y="{margin_top}" width="{stop_w:.1f}" height="{plot_height}" fill="#fecaca" opacity="0.45"/>')
    ov1_w = x_to_px(80) - x_to_px(20)
    svg.append(f'<rect x="{x_to_px(20):.1f}" y="{margin_top}" width="{ov1_w:.1f}" height="{plot_height}" fill="#fef08a" opacity="0.28"/>')
    ov2_w = x_to_px(140) - x_to_px(80)
    svg.append(f'<rect x="{x_to_px(80):.1f}" y="{margin_top}" width="{ov2_w:.1f}" height="{plot_height}" fill="#bae6fd" opacity="0.28"/>')

    # Grid & X ticks
    for d in range(0, 201, 20):
        px = x_to_px(d)
        svg.append(f'<line x1="{px:.1f}" y1="{margin_top}" x2="{px:.1f}" y2="{margin_top + plot_height}" class="grid-line"/>')
        svg.append(f'<line x1="{px:.1f}" y1="{margin_top + plot_height}" x2="{px:.1f}" y2="{margin_top + plot_height + 6}" stroke="#475569" stroke-width="1.5"/>')
        svg.append(f'<text x="{px:.1f}" y="{margin_top + plot_height + 22}" class="tick-label">{d}</text>')

    # Grid & Y ticks
    for mu_i in range(0, 11, 2):
        mu = mu_i / 10.0
        py = y_to_px(mu)
        svg.append(f'<line x1="{margin_left}" y1="{py:.1f}" x2="{margin_left + plot_width}" y2="{py:.1f}" class="grid-line"/>')
        svg.append(f'<line x1="{margin_left - 6}" y1="{py:.1f}" x2="{margin_left}" y2="{py:.1f}" stroke="#475569" stroke-width="1.5"/>')
        svg.append(f'<text x="{margin_left - 12}" y="{py + 4:.1f}" class="y-tick-label">{mu:.1f}</text>')

    # Zone headers (top inside plot, clear of legend)
    svg.append(f'<text x="{x_to_px(10):.1f}" y="{margin_top + 18}" class="zone-label" fill="#991b1b">Stop</text>')
    svg.append(f'<text x="{x_to_px(50):.1f}" y="{margin_top + 18}" class="zone-label" fill="#854d0e">Overlap 1: Near + Med [20&#8211;80 cm]</text>')
    svg.append(f'<text x="{x_to_px(110):.1f}" y="{margin_top + 18}" class="zone-label" fill="#0369a1">Overlap 2: Med + Far [80&#8211;140 cm]</text>')
    svg.append(f'<text x="{x_to_px(170):.1f}" y="{margin_top + 18}" class="zone-label" fill="#1d4ed8">Clear Path (Far = 1.0)</text>')

    # Axis labels
    svg.append(f'<text x="{margin_left + plot_width/2:.1f}" y="{height - 20}" class="axis-label" text-anchor="middle">Obstacle Distance d (cm)</text>')
    svg.append(f'<text x="26" y="{margin_top + plot_height/2:.1f}" class="axis-label" text-anchor="middle" transform="rotate(-90 26 {margin_top + plot_height/2:.1f})">Degree of Membership &#956;(d)</text>')

    # Filled polygons
    near_pts = f"{x_to_px(0):.1f},{y_to_px(1):.1f} {x_to_px(80):.1f},{y_to_px(0):.1f} {x_to_px(0):.1f},{y_to_px(0):.1f}"
    med_pts = f"{x_to_px(20):.1f},{y_to_px(0):.1f} {x_to_px(80):.1f},{y_to_px(1):.1f} {x_to_px(140):.1f},{y_to_px(0):.1f}"
    far_pts = f"{x_to_px(80):.1f},{y_to_px(0):.1f} {x_to_px(140):.1f},{y_to_px(1):.1f} {x_to_px(200):.1f},{y_to_px(1):.1f} {x_to_px(200):.1f},{y_to_px(0):.1f}"
    svg.append(f'<polygon points="{near_pts}" fill="url(#nearGrad)"/>')
    svg.append(f'<polygon points="{med_pts}" fill="url(#medGrad)"/>')
    svg.append(f'<polygon points="{far_pts}" fill="url(#farGrad)"/>')

    # Membership polylines
    svg.append(f'<polyline points="{x_to_px(0):.1f},{y_to_px(1):.1f} {x_to_px(80):.1f},{y_to_px(0):.1f} {x_to_px(200):.1f},{y_to_px(0):.1f}" fill="none" stroke="#dc2626" stroke-width="3.2" stroke-linecap="round"/>')
    svg.append(f'<polyline points="{x_to_px(0):.1f},{y_to_px(0):.1f} {x_to_px(20):.1f},{y_to_px(0):.1f} {x_to_px(80):.1f},{y_to_px(1):.1f} {x_to_px(140):.1f},{y_to_px(0):.1f} {x_to_px(200):.1f},{y_to_px(0):.1f}" fill="none" stroke="#16a34a" stroke-width="3.2" stroke-linecap="round"/>')
    svg.append(f'<polyline points="{x_to_px(0):.1f},{y_to_px(0):.1f} {x_to_px(80):.1f},{y_to_px(0):.1f} {x_to_px(140):.1f},{y_to_px(1):.1f} {x_to_px(200):.1f},{y_to_px(1):.1f}" fill="none" stroke="#2563eb" stroke-width="3.2" stroke-linecap="round"/>')

    # Worked Example 1: d = 50 cm (Near = 0.375, Med = 0.500 -> Speed = 47.1%)
    px50 = x_to_px(50)
    svg.append(f'<line x1="{px50:.1f}" y1="{margin_top + 24}" x2="{px50:.1f}" y2="{margin_top + plot_height}" stroke="#7c3aed" stroke-width="1.8" stroke-dasharray="5,4"/>')
    svg.append(f'<circle cx="{px50:.1f}" cy="{y_to_px(0.375):.1f}" r="5.5" fill="#dc2626" stroke="#ffffff" stroke-width="1.8"/>')
    svg.append(f'<circle cx="{px50:.1f}" cy="{y_to_px(0.500):.1f}" r="5.5" fill="#16a34a" stroke="#ffffff" stroke-width="1.8"/>')
    c1_x = x_to_px(21)
    c1_y = y_to_px(0.90)
    svg.append(f'''
      <rect x="{c1_x:.1f}" y="{c1_y:.1f}" width="204" height="68" rx="6" fill="#ffffff" fill-opacity="0.95" stroke="#7c3aed" stroke-width="1.4"/>
      <text x="{c1_x + 10:.1f}" y="{c1_y + 17:.1f}" class="callout-title" fill="#5b21b6">Worked Example 1: d = 50 cm</text>
      <text x="{c1_x + 10:.1f}" y="{c1_y + 33:.1f}" class="callout-body" fill="#dc2626">&#956;_Near = 30/80 = 0.375</text>
      <text x="{c1_x + 10:.1f}" y="{c1_y + 47:.1f}" class="callout-body" fill="#16a34a">&#956;_Med  = 30/60 = 0.500</text>
      <text x="{c1_x + 10:.1f}" y="{c1_y + 61:.1f}" class="callout-body" fill="#334155">v_out = 47.1% (PWM8 = 120)</text>
    ''')

    # Worked Example 2: d = 110 cm (Med = 0.500, Far = 0.500 -> Speed = 80.0%)
    px110 = x_to_px(110)
    svg.append(f'<line x1="{px110:.1f}" y1="{margin_top + 24}" x2="{px110:.1f}" y2="{margin_top + plot_height}" stroke="#0284c7" stroke-width="1.8" stroke-dasharray="5,4"/>')
    svg.append(f'<circle cx="{px110:.1f}" cy="{y_to_px(0.500):.1f}" r="6" fill="#0284c7" stroke="#ffffff" stroke-width="2"/>')
    c2_x = x_to_px(84)
    c2_y = y_to_px(0.90)
    svg.append(f'''
      <rect x="{c2_x:.1f}" y="{c2_y:.1f}" width="212" height="68" rx="6" fill="#ffffff" fill-opacity="0.95" stroke="#0284c7" stroke-width="1.4"/>
      <text x="{c2_x + 10:.1f}" y="{c2_y + 17:.1f}" class="callout-title" fill="#0369a1">Worked Example 2: d = 110 cm</text>
      <text x="{c2_x + 10:.1f}" y="{c2_y + 33:.1f}" class="callout-body" fill="#16a34a">&#956;_Med = 30/60 = 0.500</text>
      <text x="{c2_x + 10:.1f}" y="{c2_y + 47:.1f}" class="callout-body" fill="#2563eb">&#956;_Far = 30/60 = 0.500</text>
      <text x="{c2_x + 10:.1f}" y="{c2_y + 61:.1f}" class="callout-body" fill="#334155">v_out = 80.0% (PWM8 = 204)</text>
    ''')

    # Peak markers
    svg.append(f'<circle cx="{x_to_px(0):.1f}" cy="{y_to_px(1):.1f}" r="4.5" fill="#dc2626"/>')
    svg.append(f'<circle cx="{x_to_px(80):.1f}" cy="{y_to_px(1):.1f}" r="4.5" fill="#16a34a"/>')
    svg.append(f'<circle cx="{x_to_px(140):.1f}" cy="{y_to_px(1):.1f}" r="4.5" fill="#2563eb"/>')

    # Legend cleanly positioned in open area under Far=1.0 plateau (d in [142..199])
    leg_x = x_to_px(142)
    leg_y = y_to_px(0.76)
    svg.append(f'''
      <rect x="{leg_x:.1f}" y="{leg_y:.1f}" width="232" height="106" rx="8" fill="#ffffff" fill-opacity="0.96" stroke="#cbd5e1" stroke-width="1.2"/>
      <line x1="{leg_x + 12:.1f}" y1="{leg_y + 24:.1f}" x2="{leg_x + 36:.1f}" y2="{leg_y + 24:.1f}" stroke="#dc2626" stroke-width="3.2"/>
      <text x="{leg_x + 44:.1f}" y="{leg_y + 28:.1f}" class="legend-text">Near: (0, 0, 80) cm</text>
      <line x1="{leg_x + 12:.1f}" y1="{leg_y + 54:.1f}" x2="{leg_x + 36:.1f}" y2="{leg_y + 54:.1f}" stroke="#16a34a" stroke-width="3.2"/>
      <text x="{leg_x + 44:.1f}" y="{leg_y + 58:.1f}" class="legend-text">Medium: (20, 80, 140) cm</text>
      <line x1="{leg_x + 12:.1f}" y1="{leg_y + 84:.1f}" x2="{leg_x + 36:.1f}" y2="{leg_y + 84:.1f}" stroke="#2563eb" stroke-width="3.2"/>
      <text x="{leg_x + 44:.1f}" y="{leg_y + 88:.1f}" class="legend-text">Far: (80, 140, 140) cm</text>
    ''')

    svg.append('</svg>')
    with open(filepath, "w", encoding="utf-8") as fh:
        fh.write("\n".join(svg))
    print(f"Generated: {filepath}")


def create_flc_response_curve_svg(filepath: str):
    width = 960
    height = 540
    margin_left = 85
    margin_right = 105
    margin_top = 80
    margin_bottom = 76

    plot_width = width - margin_left - margin_right
    plot_height = height - margin_top - margin_bottom

    def x_to_px(d_cm: float) -> float:
        return margin_left + (d_cm / 200.0) * plot_width

    def y_to_px(pct: float) -> float:
        return margin_top + (1.0 - pct / 100.0) * plot_height

    svg = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" width="{width}" height="{height}">',
        '<defs>',
        '''
      <style>
        .title { font-family: "DejaVu Sans", Arial, sans-serif; font-size: 21px; font-weight: bold; fill: #0f172a; text-anchor: middle; }
        .subtitle { font-family: "DejaVu Sans", Arial, sans-serif; font-size: 12.5px; fill: #475569; text-anchor: middle; }
        .axis-label { font-family: "DejaVu Sans", Arial, sans-serif; font-size: 13.5px; font-weight: bold; fill: #1e293b; }
        .tick-label { font-family: "DejaVu Sans", Arial, sans-serif; font-size: 11.5px; fill: #475569; text-anchor: middle; }
        .y-tick-label { font-family: "DejaVu Sans", Arial, sans-serif; font-size: 11.5px; fill: #475569; text-anchor: end; }
        .y2-tick-label { font-family: "DejaVu Sans", Arial, sans-serif; font-size: 11px; fill: #475569; text-anchor: start; }
        .legend-text { font-family: "DejaVu Sans", Arial, sans-serif; font-size: 12px; font-weight: bold; fill: #1e293b; }
        .pt-label { font-family: "DejaVu Sans", Arial, sans-serif; font-size: 11px; font-weight: bold; fill: #312e81; text-anchor: middle; }
        .grid-line { stroke: #e2e8f0; stroke-width: 1; stroke-dasharray: 4,4; }
      </style>
      <linearGradient id="curveGrad" x1="0" y1="0" x2="0" y2="1">
        <stop offset="0%" stop-color="#4f46e5" stop-opacity="0.26"/>
        <stop offset="100%" stop-color="#4f46e5" stop-opacity="0.02"/>
      </linearGradient>
        ''',
        '</defs>',
        f'<rect width="{width}" height="{height}" fill="#ffffff"/>',
        f'<rect x="{margin_left}" y="{margin_top}" width="{plot_width}" height="{plot_height}" fill="#f8fafc" stroke="#cbd5e1" stroke-width="1.2"/>',
        f'<text x="{width/2}" y="32" class="title">Control Surface: Fuzzy Speed Output vs. Obstacle Distance</text>',
        f'<text x="{width/2}" y="54" class="subtitle">Plateau-Free Continuous Fuzzy Deceleration (Slow=30%, Med=60%, Fast=100%) vs. Crisp Bang-Bang Step</text>',
    ]

    # Safety zone shading (d <= 20 cm)
    safe_w = x_to_px(20) - x_to_px(0)
    svg.append(f'<rect x="{margin_left}" y="{margin_top}" width="{safe_w:.1f}" height="{plot_height}" fill="#fecaca" opacity="0.55"/>')
    svg.append(f'<text x="{margin_left + safe_w/2:.1f}" y="{margin_top + plot_height/2:.1f}" font-family="DejaVu Sans, Arial, sans-serif" font-size="11.5" font-weight="bold" fill="#991b1b" text-anchor="middle" transform="rotate(-90 {margin_left + safe_w/2:.1f} {margin_top + plot_height/2:.1f})">SAFETY STOP (d &#8804; 20 cm)</text>')

    # Grid & X ticks
    for d in range(0, 201, 20):
        px = x_to_px(d)
        svg.append(f'<line x1="{px:.1f}" y1="{margin_top}" x2="{px:.1f}" y2="{margin_top + plot_height}" class="grid-line"/>')
        svg.append(f'<line x1="{px:.1f}" y1="{margin_top + plot_height}" x2="{px:.1f}" y2="{margin_top + plot_height + 6}" stroke="#475569" stroke-width="1.5"/>')
        svg.append(f'<text x="{px:.1f}" y="{margin_top + plot_height + 22}" class="tick-label">{d}</text>')

    # Grid & Left/Right Y ticks (FIXED: explicit y2 on right ticks!)
    for pct in range(0, 101, 20):
        py = y_to_px(pct)
        pwm8 = FuzzyLogicController.round_half_up((pct / 100.0) * 255.0)
        pca12 = FuzzyLogicController.map_pwm8_to_pca12(pwm8)
        svg.append(f'<line x1="{margin_left}" y1="{py:.1f}" x2="{margin_left + plot_width}" y2="{py:.1f}" class="grid-line"/>')
        svg.append(f'<line x1="{margin_left - 6}" y1="{py:.1f}" x2="{margin_left}" y2="{py:.1f}" stroke="#475569" stroke-width="1.5"/>')
        svg.append(f'<text x="{margin_left - 12}" y="{py + 4:.1f}" class="y-tick-label">{pct}%</text>')

        rx = margin_left + plot_width
        svg.append(f'<line x1="{rx}" y1="{py:.1f}" x2="{rx + 6}" y2="{py:.1f}" stroke="#475569" stroke-width="1.5"/>')
        svg.append(f'<text x="{rx + 10}" y="{py + 4:.1f}" class="y2-tick-label">{pwm8} / {pca12}</text>')

    # Axis labels
    svg.append(f'<text x="{margin_left + plot_width/2:.1f}" y="{height - 20}" class="axis-label" text-anchor="middle">Obstacle Distance d (cm)</text>')
    svg.append(f'<text x="26" y="{margin_top + plot_height/2:.1f}" class="axis-label" text-anchor="middle" transform="rotate(-90 26 {margin_top + plot_height/2:.1f})">Defuzzified Motor Speed v_out (%)</text>')
    svg.append(f'<text x="{width - 16}" y="{margin_top + plot_height/2:.1f}" class="axis-label" text-anchor="middle" transform="rotate(90 {width - 16} {margin_top + plot_height/2:.1f})">PWM8 (0&#8211;255) / PCA12 (0&#8211;3200)</text>')

    # Sample fuzzy response curve across (20.1 .. 200.0 cm)
    fuzzy_pts = []
    for tenth in range(201, 2001, 5):
        d_val = tenth / 10.0
        r = FuzzyLogicController.compute(d_val)
        fuzzy_pts.append((d_val, r.speed_percent))
    if fuzzy_pts[-1][0] < 200.0:
        fuzzy_pts.append((200.0, FuzzyLogicController.compute(200.0).speed_percent))

    # Area fill under fuzzy curve
    poly_pts = (
        f"{x_to_px(0):.1f},{y_to_px(0):.1f} {x_to_px(20):.1f},{y_to_px(0):.1f} "
        + " ".join(f"{x_to_px(d):.1f},{y_to_px(sp):.1f}" for d, sp in fuzzy_pts)
        + f" {x_to_px(200):.1f},{y_to_px(0):.1f}"
    )
    svg.append(f'<polygon points="{poly_pts}" fill="url(#curveGrad)"/>')

    # Crisp bang-bang reference curve (0% <= 20 cm, 100% > 20 cm)
    crisp_path = (
        f"M {x_to_px(0):.1f},{y_to_px(0):.1f} "
        f"L {x_to_px(20):.1f},{y_to_px(0):.1f} "
        f"L {x_to_px(20):.1f},{y_to_px(100):.1f} "
        f"L {x_to_px(200):.1f},{y_to_px(100):.1f}"
    )
    svg.append(f'<path d="{crisp_path}" fill="none" stroke="#ef4444" stroke-width="2.4" stroke-dasharray="7,5"/>')

    # Fuzzy curve path
    fuzzy_path = (
        f"M {x_to_px(0):.1f},{y_to_px(0):.1f} "
        f"L {x_to_px(20):.1f},{y_to_px(0):.1f} "
        + " ".join(f"L {x_to_px(d):.1f},{y_to_px(sp):.1f}" for d, sp in fuzzy_pts)
    )
    svg.append(f'<path d="{fuzzy_path}" fill="none" stroke="#4f46e5" stroke-width="3.5" stroke-linecap="round"/>')

    # Key annotated test points (carefully offset to avoid curve & border overlap)
    annotated_points = [
        (25.0,  14,  18),
        (50.0, -14, -14),
        (80.0, -12, -14),
        (110.0, -14, -14),
        (140.0,   0,  22),
        (180.0,   0,  22),
    ]
    for td, dx, dy in annotated_points:
        r = FuzzyLogicController.compute(td)
        px = x_to_px(td)
        py = y_to_px(r.speed_percent)
        svg.append(f'<circle cx="{px:.1f}" cy="{py:.1f}" r="5.2" fill="#4f46e5" stroke="#ffffff" stroke-width="2"/>')
        svg.append(f'<text x="{px + dx:.1f}" y="{py + dy:.1f}" class="pt-label">{r.speed_percent:.1f}%</text>')

    # Legend in clean open bottom-right quadrant
    leg_x = x_to_px(108)
    leg_y = y_to_px(34)
    svg.append(f'''
      <rect x="{leg_x:.1f}" y="{leg_y:.1f}" width="340" height="104" rx="8" fill="#ffffff" fill-opacity="0.96" stroke="#cbd5e1" stroke-width="1.2"/>
      <line x1="{leg_x + 14:.1f}" y1="{leg_y + 26:.1f}" x2="{leg_x + 48:.1f}" y2="{leg_y + 26:.1f}" stroke="#4f46e5" stroke-width="3.5"/>
      <text x="{leg_x + 58:.1f}" y="{leg_y + 30:.1f}" class="legend-text">Fuzzy Logic Control (Smooth Ramp)</text>
      <line x1="{leg_x + 14:.1f}" y1="{leg_y + 56:.1f}" x2="{leg_x + 48:.1f}" y2="{leg_y + 56:.1f}" stroke="#ef4444" stroke-width="2.4" stroke-dasharray="7,5"/>
      <text x="{leg_x + 58:.1f}" y="{leg_y + 60:.1f}" class="legend-text">Crisp Bang-Bang Control (Abrupt Step)</text>
      <rect x="{leg_x + 14:.1f}" y="{leg_y + 76:.1f}" width="34" height="14" fill="#fecaca" stroke="#b91c1c" stroke-width="1"/>
      <text x="{leg_x + 58:.1f}" y="{leg_y + 87:.1f}" class="legend-text" fill="#7f1d1d">Safety Stop &amp; Evade Zone (d &#8804; 20 cm)</text>
    ''')

    svg.append('</svg>')
    with open(filepath, "w", encoding="utf-8") as fh:
        fh.write("\n".join(svg))
    print(f"Generated: {filepath}")


def create_system_block_diagram_svg(filepath: str):
    width = 960
    height = 420

    svg = []
    svg.append(f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" width="{width}" height="{height}">')
    svg.append('<defs>')
    svg.append('''
      <style>
        .diag-title { font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif; font-size: 20px; font-weight: bold; fill: #0f172a; text-anchor: middle; }
        .box-title { font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif; font-size: 14px; font-weight: bold; fill: #ffffff; text-anchor: middle; }
        .box-sub { font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif; font-size: 11px; fill: #f1f5f9; text-anchor: middle; }
        .conn-label { font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif; font-size: 11px; font-weight: 600; fill: #334155; text-anchor: middle; }
        .flc-boundary { stroke: #6366f1; stroke-width: 2; stroke-dasharray: 6,6; fill: #eef2ff; fill-opacity: 0.5; }
      </style>
      <marker id="arrow" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse">
        <path d="M 0 1 L 10 5 L 0 9 z" fill="#334155"/>
      </marker>
      <marker id="arrow-blue" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse">
        <path d="M 0 1 L 10 5 L 0 9 z" fill="#4f46e5"/>
      </marker>
    ''')
    svg.append('</defs>')

    # Background
    svg.append(f'<rect width="{width}" height="{height}" fill="#ffffff" rx="12"/>')
    svg.append(f'<text x="{width/2}" y="36" class="diag-title">System Block Diagram: Closed-Loop Fuzzy Logic Robot Speed Control</text>')

    # FLC Boundary Box
    svg.append('<rect x="180" y="70" width="460" height="220" rx="10" class="flc-boundary"/>')
    svg.append('<text x="410" y="92" font-family="sans-serif" font-size="13" font-weight="bold" fill="#4338ca" text-anchor="middle">FUZZY LOGIC CONTROLLER (FLC) ENGINE (ESP32 / Arduino Uno)</text>')

    # Stage 1: HC-SR04 Sensor Box
    svg.append('''
      <rect x="25" y="140" width="125" height="85" rx="8" fill="#0284c7" stroke="#0369a1" stroke-width="2"/>
      <text x="87" y="170" class="box-title">HC-SR04</text>
      <text x="87" y="190" class="box-sub">Ultrasonic</text>
      <text x="87" y="206" class="box-sub">Sensor (2-400cm)</text>
    ''')

    # Arrow 1: Sensor to Fuzzifier
    svg.append('''
      <line x1="150" y1="182" x2="200" y2="182" stroke="#334155" stroke-width="2.5" marker-end="url(#arrow)"/>
      <text x="175" y="172" class="conn-label">Distance d</text>
    ''')

    # Inside FLC 1: Fuzzifier
    svg.append('''
      <rect x="205" y="140" width="125" height="85" rx="8" fill="#4f46e5" stroke="#3730a3" stroke-width="2"/>
      <text x="267" y="168" class="box-title">Fuzzifier</text>
      <text x="267" y="188" class="box-sub">Triangular MFs</text>
      <text x="267" y="204" class="box-sub">Near, Med, Far</text>
    ''')

    # Arrow 2: Fuzzifier to Rule Base
    svg.append('''
      <line x1="330" y1="182" x2="370" y2="182" stroke="#4f46e5" stroke-width="2.5" marker-end="url(#arrow-blue)"/>
      <text x="350" y="165" class="conn-label">μ_Near, μ_Med</text>
      <text x="350" y="177" class="conn-label">μ_Far</text>
    ''')

    # Inside FLC 2: Rule Base
    svg.append('''
      <rect x="375" y="140" width="125" height="85" rx="8" fill="#6366f1" stroke="#4338ca" stroke-width="2"/>
      <text x="437" y="168" class="box-title">Rule Base</text>
      <text x="437" y="188" class="box-sub">Mamdani Rules</text>
      <text x="437" y="204" class="box-sub">(R1, R2, R3)</text>
    ''')

    # Arrow 3: Rule Base to Defuzzifier
    svg.append('''
      <line x1="500" y1="182" x2="540" y2="182" stroke="#4f46e5" stroke-width="2.5" marker-end="url(#arrow-blue)"/>
      <text x="520" y="172" class="conn-label">Rule Fires</text>
    ''')

    # Inside FLC 3: Defuzzifier
    svg.append('''
      <rect x="545" y="140" width="125" height="85" rx="8" fill="#4f46e5" stroke="#3730a3" stroke-width="2"/>
      <text x="607" y="168" class="box-title">Defuzzifier</text>
      <text x="607" y="188" class="box-sub">Weighted Avg /</text>
      <text x="607" y="204" class="box-sub">Centroid (v_out)</text>
    ''')

    # Arrow 4: FLC to L298N
    svg.append('''
      <line x1="670" y1="182" x2="720" y2="182" stroke="#334155" stroke-width="2.5" marker-end="url(#arrow)"/>
      <text x="695" y="170" class="conn-label">PWM</text>
      <text x="695" y="196" class="conn-label">(0 - 255)</text>
    ''')

    # Stage 5: L298N Motor Driver
    svg.append('''
      <rect x="725" y="140" width="105" height="85" rx="8" fill="#d97706" stroke="#b45309" stroke-width="2"/>
      <text x="777" y="168" class="box-title">L298N</text>
      <text x="777" y="188" class="box-sub">Dual H-Bridge</text>
      <text x="777" y="204" class="box-sub">Motor Driver</text>
    ''')

    # Arrow 5: L298N to Motors
    svg.append('''
      <line x1="830" y1="182" x2="865" y2="182" stroke="#334155" stroke-width="2.5" marker-end="url(#arrow)"/>
    ''')

    # Stage 6: DC Geared Motors
    svg.append('''
      <rect x="870" y="140" width="75" height="85" rx="8" fill="#15803d" stroke="#166534" stroke-width="2"/>
      <text x="907" y="168" class="box-title">DC</text>
      <text x="907" y="188" class="box-sub">Geared</text>
      <text x="907" y="204" class="box-sub">Motors</text>
    ''')

    # Environmental Feedback Loop
    svg.append('''
      <path d="M 907 225 L 907 340 L 87 340 L 87 225" fill="none" stroke="#64748b" stroke-width="2" stroke-dasharray="6,6" marker-end="url(#arrow)"/>
      <rect x="370" y="325" width="220" height="30" rx="4" fill="#ffffff" stroke="#cbd5e1" stroke-width="1"/>
      <text x="480" y="345" font-family="sans-serif" font-size="12" font-weight="600" fill="#475569" text-anchor="middle">Physical Robot Movement &amp; Obstacle Range</text>
    ''')

    svg.append('</svg>')

    with open(filepath, 'w', encoding='utf-8') as f:
        f.write('\n'.join(svg))
    print(f"Generated: {filepath}")


def convert_svgs_to_png():
    """Converts SVGs to high-resolution PNGs using ImageMagick."""
    svg_files = [
        ("images/membership_functions.svg", "images/membership_functions.png"),
        ("images/flc_speed_response_curve.svg", "images/flc_speed_response_curve.png"),
        ("images/system_block_diagram.svg", "images/system_block_diagram.png")
    ]
    for svg_f, png_f in svg_files:
        try:
            res = subprocess.run(["convert", "-density", "200", svg_f, png_f], capture_output=True, text=True)
            if res.returncode == 0:
                print(f"Converted {svg_f} -> {png_f}")
            else:
                print(f"Convert warning for {svg_f}: {res.stderr}")
        except Exception as e:
            print(f"Error converting {svg_f}: {e}")


if __name__ == "__main__":
    os.makedirs("images", exist_ok=True)
    create_membership_functions_svg("images/membership_functions.svg")
    create_flc_response_curve_svg("images/flc_speed_response_curve.svg")
    create_system_block_diagram_svg("images/system_block_diagram.svg")
    convert_svgs_to_png()