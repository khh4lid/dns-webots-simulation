"""Build the README diagrams as PNG images from HTML and CSS.

Four diagrams, written to ``assets/diagrams/``:

* ``architecture.png`` -- how the system works, from the world to the paper;
* ``objectives.png``   -- the goal and the seven objectives;
* ``benchmark.png``    -- the benchmark paper next to our study;
* ``team.png``         -- who does what.

Each diagram is a fixed-size HTML page rendered by headless Chrome
(Playwright), so the text stays sharp and the layout is exact.

Usage::

    python scripts/make_diagrams.py            # all four
    python scripts/make_diagrams.py team       # one
"""
from __future__ import annotations

import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "assets" / "diagrams"

# Okabe-Ito colours, as in scripts/dns_style.py
BLUE, GREEN, ORANGE, RED = "#0072B2", "#009E73", "#E69F00", "#D55E00"
PURPLE, SKY, INK, MUTED = "#CC79A7", "#56B4E9", "#1f2937", "#6b7280"

BASE_CSS = f"""
* {{ box-sizing: border-box; margin: 0; padding: 0; }}
body {{ font-family: 'Inter', 'DejaVu Sans', sans-serif; color: {INK}; background: #ffffff; }}
.canvas {{ position: relative; background: #ffffff; }}
.title {{ position: absolute; left: 48px; top: 34px; font-size: 38px; font-weight: 800; letter-spacing: -0.5px; }}
.subtitle {{ position: absolute; left: 50px; top: 88px; font-size: 19px; color: {MUTED}; }}
.box {{ position: absolute; border-radius: 18px; background: #ffffff; border: 2px solid #e5e7eb;
        box-shadow: 0 6px 18px rgba(17, 24, 39, 0.07); padding: 18px 20px; }}
.box h3 {{ font-size: 21px; font-weight: 750; margin-bottom: 8px; line-height: 1.2; }}
.box .step {{ display: inline-block; width: 30px; height: 30px; border-radius: 50%; color: #fff; font-size: 16px;
              font-weight: 800; text-align: center; line-height: 30px; margin-right: 8px; vertical-align: 2px; }}
.box ul {{ list-style: none; }}
.box li {{ font-size: 16px; line-height: 1.45; color: #374151; padding-left: 14px; position: relative; }}
.box li::before {{ content: ""; position: absolute; left: 0; top: 10px; width: 6px; height: 6px; border-radius: 50%;
                   background: #9ca3af; }}
.chip {{ display: inline-block; font-size: 14px; font-weight: 700; padding: 4px 11px; border-radius: 999px;
         margin-top: 10px; margin-right: 6px; color: #fff; }}
.label {{ position: absolute; font-size: 15px; font-weight: 600; color: #374151; background: #ffffff;
          padding: 2px 8px; border-radius: 6px; white-space: nowrap; }}
.note {{ position: absolute; font-size: 15px; color: {MUTED}; }}
"""


def chip(text: str, colour: str) -> str:
    return f'<span class="chip" style="background:{colour}">{text}</span>'


def box(x, y, w, h, title, lines, colour, step=None, chips="", extra_style="", inner=""):
    head = (f'<span class="step" style="background:{colour}">{step}</span>' if step else "") + title
    items = "".join(f"<li>{line}</li>" for line in lines)
    return (f'<div class="box" style="left:{x}px;top:{y}px;width:{w}px;height:{h}px;'
            f'border-top:6px solid {colour};{extra_style}"><h3>{head}</h3><ul>{items}</ul>{inner}{chips}</div>')


def arrow_svg(width, height, paths):
    """paths: (points, colour, dashed). Polylines with rounded joints and an arrowhead."""
    defs, body = [], []
    for i, (points, colour, dashed) in enumerate(paths):
        mid = f"m{i}"
        defs.append(f'<marker id="{mid}" viewBox="0 0 10 10" refX="8.5" refY="5" markerWidth="7" '
                    f'markerHeight="7" orient="auto-start-reverse"><path d="M 0 0 L 10 5 L 0 10 z" '
                    f'fill="{colour}"/></marker>')
        d = "M " + " L ".join(f"{x} {y}" for x, y in points)
        dash = ' stroke-dasharray="9 7"' if dashed else ""
        body.append(f'<path d="{d}" fill="none" stroke="{colour}" stroke-width="3.5" stroke-linejoin="round"'
                    f' stroke-linecap="round"{dash} marker-end="url(#{mid})"/>')
    return (f'<svg width="{width}" height="{height}" style="position:absolute;left:0;top:0" '
            f'xmlns="http://www.w3.org/2000/svg"><defs>{"".join(defs)}</defs>{"".join(body)}</svg>')


def page(width, height, inner):
    return (f"<!DOCTYPE html><html><head><meta charset='utf-8'><style>{BASE_CSS}</style></head>"
            f"<body><div class='canvas' style='width:{width}px;height:{height}px'>{inner}</div></body></html>")


# ------------------------------------------------------------------ diagrams
def architecture() -> tuple[str, int, int]:
    W, H = 1600, 870
    row1, h1 = 220, 230
    y_mid = row1 + h1 // 2
    a = (40, row1, 300, h1)
    b = (380, row1, 250, h1)
    c = (670, row1, 250, h1)
    d = (960, row1, 260, h1)
    e = (1260, row1 - 20, 300, h1 + 75)
    row2, h2 = 610, 205
    r = (40, row2, 300, h2)
    hh = (470, row2, 640, h2)
    p = (1260, row2, 300, h2)
    parts = [
        '<div class="title">How DNS works</div>',
        '<div class="subtitle">One loop every 0.2 s: the world, the drone, its LiDAR and a navigation method. '
        'Every episode is logged and scored the same way.</div>',
        box(*a, "Webots world", ["four worlds matched to the benchmark", "new layout every seed",
                                 "new start and goal every episode",
                                 "walking people, a driving van"], GREEN,
            step=1, chips=chip("Khaled", GREEN)),
        box(*b, "Quadrotor", ["Webots physics, 8 ms", "autopilot at 125 Hz", "flies at 1.0 m, fixed heading"],
            BLUE, step=2),
        box(*c, "360° LiDAR", ["720 beams, 0.5° apart", "range 5 m", "one scan plane at 1.14 m"], SKY, step=3),
        box(*d, "LiDAR processing 1.0.0 (opt-in)",
            ["12 sectors with validity", "refuses a reading that cannot be real",
             "noise model still to come"], PURPLE, step=4,
            chips=chip("Tao Wan", PURPLE)),
        box(*e, "Navigation", [], ORANGE, step=5, inner=(
            f'<div style="border:2px solid #f3e3bf;border-radius:12px;padding:10px 12px;margin-bottom:10px">'
            f'<div style="font-weight:750;font-size:18px">PPO policy</div>'
            f'<div style="font-size:15px;color:#374151">learns from many seeds</div>{chip("Spencer", ORANGE)}</div>'
            f'<div style="border:2px solid #f3e3bf;border-radius:12px;padding:10px 12px">'
            f'<div style="font-weight:750;font-size:18px">A* and RRT baselines</div>'
            f'<div style="font-size:15px;color:#374151">classical planners, same sensing</div>'
            f'{chip("Ariana", ORANGE)}</div>')),
        box(*r, "Benchmark review", ["checks the worlds and the test protocol against the benchmark paper"],
            RED, chips=chip("Raina", RED)),
        box(*hh, "Evaluation harness", ["300 episodes per method, world and version",
                                        "150 steps · success within 0.4 m and 1 m",
                                        "collisions, clearance, near misses, time",
                                        "Wilson intervals · Holm-corrected tests"], GREEN, step=6,
            chips=chip("Khaled", GREEN)),
        box(*p, "Q1 journal paper", ["tables and figures with intervals", "open worlds, code and data"], INK,
            step=7),
    ]
    right = lambda bx: (bx[0] + bx[2], y_mid)
    left = lambda bx: (bx[0], y_mid)
    loop_y = 150
    paths = [
        ([right(a), (b[0] - 4, y_mid)], INK, False),
        ([right(b), (c[0] - 4, y_mid)], INK, False),
        ([right(c), (d[0] - 4, y_mid)], INK, False),
        ([right(d), (e[0] - 4, y_mid)], INK, False),
        ([(e[0] + e[2] // 2, e[1]), (e[0] + e[2] // 2, loop_y), (b[0] + b[2] // 2, loop_y),
          (b[0] + b[2] // 2, b[1] - 4)], ORANGE, False),
        ([(b[0] + 190, b[1] + b[3]), (b[0] + 190, hh[1] - 4)], GREEN, False),
        ([(hh[0] + hh[2], row2 + h2 // 2), (p[0] - 4, row2 + h2 // 2)], INK, False),
        ([(r[0] + r[2] // 2, r[1]), (r[0] + r[2] // 2, a[1] + a[3] + 4)], RED, True),
        ([(r[0] + r[2], row2 + h2 // 2), (hh[0] - 4, row2 + h2 // 2)], RED, True),
    ]
    parts.append(arrow_svg(W, H, paths))
    parts += [
        f'<div class="label" style="left:{(b[0] + e[0]) // 2 + 80}px;top:{loop_y - 15}px;color:{ORANGE}">'
        'velocity command every 0.2 s (up to 1.2 m/s per axis)</div>',
        f'<div class="label" style="left:{b[0] + 200}px;top:{(b[1] + b[3] + hh[1]) // 2 - 12}px">'
        'every episode logged</div>',
        f'<div class="label" style="left:{r[0] + r[2] // 2 + 12}px;top:{(a[1] + a[3] + r[1]) // 2 - 12}px;'
        f'color:{RED}">maps match the benchmark?</div>',
        f'<div class="label" style="left:{r[0] + r[2] + 18}px;top:{row2 + h2 // 2 - 40}px;color:{RED}">'
        'same protocol?</div>',
        f'<div class="label" style="left:{hh[0] + hh[2] + 14}px;top:{row2 + h2 // 2 - 40}px">results</div>',
        f'<div class="note" style="left:48px;top:{H - 34}px">Solid arrows: data. Dashed arrows: review. '
        'The policy sees 52 numbers: the goal, its own velocity and two LiDAR frames.</div>',
    ]
    return page(W, H, "".join(parts)), W, H


OBJECTIVES = [
    ("O1", "LiDAR only", "No camera, no map, no extra sensor at test time.", ["Tao Wan", "Spencer"], SKY),
    ("O2", "Dynamic tasks", "A new start and goal every episode and a new layout every seed, in four "
     "benchmark worlds.", ["Khaled", "Raina"], GREEN),
    ("O3", "Hard moving obstacles", "Walkers from behind, from cover, who stop or turn suddenly, "
     "and moving vehicles; each case reported on its own.", ["Khaled", "Spencer"], RED),
    ("O4", "A better PPO", "Beats the Phase 1 PPO and A*/RRT on worlds it never trained on.", ["Spencer", "Ariana"],
     ORANGE),
    ("O5", "Benchmark-grade evaluation", "300 episodes, 150 steps, success at 0.4 m and 1 m, with intervals.",
     ["Khaled", "Raina"], BLUE),
    ("O6", "Robust to LiDAR errors", "Holds up under range noise, missing beams and a tilting mount.",
     ["Tao Wan"], PURPLE),
    ("O7", "Verified and reproducible", "Every world checked in Webots; every number traceable to a file.",
     ["Khaled"], INK),
]
PERSON_COLOUR = {"Khaled": GREEN, "Spencer": ORANGE, "Tao Wan": PURPLE, "Ariana": "#b45309", "Raina": RED}


def objectives() -> tuple[str, int, int]:
    W, H = 1600, 950
    parts = [
        '<div class="title">Our objectives</div>',
        '<div class="subtitle">Seven objectives, each with a measurable test. Together they answer the '
        'benchmark paper\'s open problems.</div>',
        f'<div class="box" style="left:48px;top:140px;width:1504px;height:138px;border:none;'
        f'background:linear-gradient(90deg,{BLUE},{GREEN});color:#fff;padding:22px 30px">'
        '<div style="font-size:16px;font-weight:700;opacity:.9;letter-spacing:1px">THE GOAL</div>'
        '<div style="font-size:27px;font-weight:750;line-height:1.3;margin-top:6px">A drone that flies to a new '
        'goal every episode using only a 360° LiDAR, and beats classical planners under the benchmark\'s own '
        'protocol.</div></div>',
    ]
    cw, ch, gap = 362, 268, 19
    for i, (num, title, line, owners, colour) in enumerate(OBJECTIVES):
        col, row = i % 4, i // 4
        x = 48 + col * (cw + gap)
        y = 312 + row * (ch + gap)
        chips = "".join(chip(o, PERSON_COLOUR[o]) for o in owners)
        parts.append(
            f'<div class="box" style="left:{x}px;top:{y}px;width:{cw}px;height:{ch}px;border-top:8px solid {colour}">'
            f'<div style="font-size:46px;font-weight:850;color:{colour};line-height:1">{num}</div>'
            f'<div style="font-size:22px;font-weight:780;margin-top:10px">{title}</div>'
            f'<div style="font-size:17px;color:#374151;line-height:1.45;margin-top:8px">{line}</div>'
            f'<div style="position:absolute;bottom:18px;left:20px">{chips}</div></div>')
    x = 48 + 3 * (cw + gap)
    y = 312 + (ch + gap)
    parts.append(
        f'<div class="box" style="left:{x}px;top:{y}px;width:{cw}px;height:{ch}px;background:#111827;'
        f'border:none;color:#fff">'
        '<div style="font-size:16px;font-weight:700;letter-spacing:1px;opacity:.8">THE OUTCOME</div>'
        '<div style="font-size:26px;font-weight:800;margin-top:12px;line-height:1.25">A Q1 journal paper</div>'
        '<div style="font-size:17px;line-height:1.5;margin-top:10px;opacity:.9">an open, verified benchmark · '
        'an improved LiDAR-only PPO · a fair comparison with classical planners</div></div>')
    parts.append(f'<div class="note" style="left:48px;top:{H - 34}px">Measured on test seeds never used in '
                 'training. Details and the "done when" test of each objective: docs/RESEARCH_PLAN.md</div>')
    return page(W, H, "".join(parts)), W, H


ROWS = [
    ("Sensor", "forward RGB-D camera, 90° × 60°", "360° 2D LiDAR, 720 beams, 5 m"),
    ("Simulator", "Gazebo with ROS, Hector quadrotor", "Webots R2025a, rigid-body quadrotor"),
    ("Learning", "D3QN, 8 discrete actions", "PPO, continuous velocity commands"),
    ("Start and goal", "goal fixed at (10, 0)", "new start and goal every episode"),
    ("Obstacle layout", "fixed per scene", "new layout every seed"),
    ("Moving obstacles", "2–4 pedestrians on fixed paths",
     "5–9 at rush hour: one from behind, walkers who stop and turn, "
     "a vehicle in 3 of the 4 worlds"),
    ("Tested on", "the 4 scenes it trained on", "test seeds never used in training"),
    ("Success", "within 1 m", "within 0.4 m, and within 1 m as theirs"),
    ("Statistics", "point estimates only", "Wilson intervals, Holm-corrected tests"),
    ("Known weak spot", "collisions with people from behind", "tested on purpose, reported on its own"),
]


def benchmark() -> tuple[str, int, int]:
    W = 1600
    top, rh = 250, 64
    H = top + rh * len(ROWS) + 150
    parts = [
        '<div class="title">The benchmark, and how we go further</div>',
        '<div class="subtitle">H. Wang, F. Zhou and Q. Wu, IEEE Transactions on Vehicular Technology 75(3), '
        '4019–4031, 2026 · doi:10.1109/TVT.2025.3614493</div>',
        f'<div class="box" style="left:300px;top:150px;width:540px;height:70px;border-top:6px solid {MUTED};'
        f'padding:14px 22px"><div style="font-size:22px;font-weight:800">The benchmark paper</div></div>',
        f'<div class="box" style="left:1000px;top:150px;width:552px;height:70px;border-top:6px solid {GREEN};'
        f'padding:14px 22px"><div style="font-size:22px;font-weight:800;color:{GREEN}">Our study (DNS)</div></div>',
    ]
    for i, (name, theirs, ours) in enumerate(ROWS):
        y = top + i * rh
        shade = "#f9fafb" if i % 2 == 0 else "#ffffff"
        parts.append(
            f'<div style="position:absolute;left:48px;top:{y}px;width:1504px;height:{rh - 8}px;background:{shade};'
            f'border-radius:12px"></div>'
            f'<div style="position:absolute;left:66px;top:{y + 18}px;font-size:18px;font-weight:750;width:220px">'
            f'{name}</div>'
            f'<div style="position:absolute;left:322px;top:{y + 18}px;font-size:18px;color:#4b5563;width:520px">'
            f'{theirs}</div>'
            f'<div style="position:absolute;left:870px;top:{y + 12}px;font-size:26px;color:{GREEN};font-weight:800">'
            f'→</div>'
            f'<div style="position:absolute;left:1022px;top:{y + 18}px;font-size:18px;font-weight:650;width:520px">'
            f'{ours}</div>')
    y = top + rh * len(ROWS) + 14
    parts.append(
        f'<div class="box" style="left:48px;top:{y}px;width:1504px;height:72px;background:#ecfdf5;'
        f'border:2px solid #a7f3d0;padding:18px 24px"><span style="font-size:19px;font-weight:750">'
        f'Same protocol where it matters:</span> <span style="font-size:19px">300 episodes per method and scene · '
        f'150-step limit · success within 1 m also reported. Their published numbers are context, not a '
        f'head-to-head result: the simulator, sensor and drone differ.</span></div>')
    return page(W, H, "".join(parts)), W, H


TEAM = [
    ("Khaled", "Simulation and evaluation", "WP-ENV · WP-EVAL", GREEN,
     ["builds the worlds and their Webots checks", "runs the evaluation harness and statistics",
      "keeps the repository and its evidence"]),
    ("Spencer", "PPO policy", "WP-PPO", ORANGE,
     ["trains the improved PPO on the training seeds", "curriculum: empty, with people, rush hour",
      "five seeds per variant, one ablation per change"]),
    ("Tao Wan", "LiDAR processing", "WP-SENS", PURPLE,
     ["turns the 720-beam scan into the observation", "noise, dropout and tilt models",
      "checks the LiDAR against the geometry"]),
    ("Ariana", "Classical baselines", "WP-BASE", "#b45309",
     ["A* and RRT flown in Webots", "with a known map, and with LiDAR replanning",
      "the same commands and limits as PPO"]),
    ("Raina", "Benchmark review", "WP-BENCH · with Khaled", RED,
     ["checks our worlds against the benchmark paper", "checks the test protocol matches it",
      "keeps the comparison table for the paper"]),
    ("The supervisor", "Direction", "decisions", INK,
     ["sets the direction of the study", "makes the decisions at the gates",
      "target: a Q1 journal paper"]),
]


def team() -> tuple[str, int, int]:
    W, H = 1600, 790
    parts = ['<div class="title">Who does what</div>',
             '<div class="subtitle">Work packages from the research plan. Every method is scored by the same '
             'harness on the same test seeds.</div>']
    cw, ch, gx, gy = 488, 238, 20, 22
    for i, (name, role, wp, colour, items) in enumerate(TEAM):
        col, row = i % 3, i // 3
        x, y = 48 + col * (cw + gx), 140 + row * (ch + gy)
        lis = "".join(f"<li>{t}</li>" for t in items)
        parts.append(
            f'<div class="box" style="left:{x}px;top:{y}px;width:{cw}px;height:{ch}px;border-top:8px solid {colour}">'
            f'<div style="display:flex;align-items:center;gap:14px">'
            f'<div style="width:58px;height:58px;border-radius:50%;background:{colour};color:#fff;font-size:24px;'
            f'font-weight:800;text-align:center;line-height:58px">{"SV" if name == "The supervisor" else name[0]}</div>'
            f'<div><div style="font-size:25px;font-weight:800">{name}</div>'
            f'<div style="font-size:17px;color:#374151;font-weight:650">{role}</div>'
            f'<div style="font-size:14px;color:{MUTED};font-weight:600;white-space:nowrap">{wp}</div></div></div>'
            f'<ul style="margin-top:14px">{lis}</ul></div>')
    y = 140 + 2 * (ch + gy) + 6
    flow = [("Khaled", "worlds + seeds", GREEN), ("Tao Wan", "observation", PURPLE),
            ("Spencer · Ariana", "controllers", ORANGE), ("Khaled", "harness", GREEN),
            ("Raina", "benchmark check", RED), ("paper", "", INK)]
    x = 48
    chips = []
    for k, (who, what, colour) in enumerate(flow):
        label = f'<b>{who}</b>' + (f'<span style="opacity:.85"> · {what}</span>' if what else "")
        chips.append(f'<span style="display:inline-block;background:{colour};color:#fff;border-radius:999px;'
                     f'padding:9px 18px;font-size:17px">{label}</span>')
    arrow = f'<span style="font-size:24px;font-weight:800;color:{MUTED};margin:0 10px">→</span>'
    parts.append(f'<div style="position:absolute;left:{x}px;top:{y}px;width:1504px">{arrow.join(chips)}</div>')
    return page(W, H, "".join(parts)), W, H


DIAGRAMS = {"architecture": architecture, "objectives": objectives, "benchmark": benchmark, "team": team}


#: Where to find Chrome. DNS_CHROME wins; then the usual places on each
#: platform; then Playwright's own Chromium, which is what makes this run on a
#: machine with no Chrome installed at all.
CHROME_CANDIDATES = (
    "/usr/bin/google-chrome",
    "/usr/bin/chromium",
    "C:/Program Files/Google/Chrome/Application/chrome.exe",
    "C:/Program Files (x86)/Google/Chrome/Application/chrome.exe",
)


def chrome_path() -> str | None:
    """An explicit Chrome to use, or None to let Playwright pick its own."""
    override = os.environ.get("DNS_CHROME")
    if override:
        if not Path(override).is_file():
            raise SystemExit(f"DNS_CHROME={override} is not a file")
        return override
    for candidate in CHROME_CANDIDATES:
        if Path(candidate).is_file():
            return candidate
    return None


def render(names):
    from playwright.sync_api import sync_playwright
    OUT.mkdir(parents=True, exist_ok=True)
    executable = chrome_path()
    launch: dict = {"args": ["--no-sandbox"]}
    if executable:
        launch["executable_path"] = executable
    print(f"[diagrams] browser: {executable or "Playwright's bundled Chromium"}")
    with sync_playwright() as p:
        browser = p.chromium.launch(**launch)
        for name in names:
            html, w, h = DIAGRAMS[name]()
            pg = browser.new_page(viewport={"width": w, "height": h}, device_scale_factor=1.25)
            pg.set_content(html, wait_until="load")
            pg.wait_for_timeout(300)
            target = OUT / f"{name}.png"
            pg.screenshot(path=str(target), clip={"x": 0, "y": 0, "width": w, "height": h})
            pg.close()
            print(f"{target.relative_to(ROOT)}  {target.stat().st_size // 1024} KB")
        browser.close()


if __name__ == "__main__":
    render(sys.argv[1:] or list(DIAGRAMS))
