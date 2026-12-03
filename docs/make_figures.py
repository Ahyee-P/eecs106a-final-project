"""Board figures for the docs (SVG): the hole-id map and one picture per ball layout.

    python3 docs/make_figures.py        # from anywhere; needs numpy + pyyaml, no ROS

Layouts are expanded with the same code record_bag uses for its ground-truth labels, so the
pictures always match the labels. Output: docs/board_hole_map.svg, docs/layouts/<name>.svg.
"""
import os, sys, yaml
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'src/cc_tools'), os.path.join(ROOT, 'src/cc_board')]
from cc_tools import layouts as lay
from cc_tools.paths import config_path, load_board

FILL = {'black': '#1a1a1a', 'white': '#ffffff', 'red': '#d7263d', 'yellow': '#f6c90e',
        'green': '#2a9d4b', 'blue': '#1f5fd1'}
TEXT = {'black': '#fff', 'white': '#000', 'red': '#fff', 'yellow': '#000', 'green': '#fff', 'blue': '#fff'}
S, BW, H, PANEL = 1400, 1000, 1150, 330
board = load_board()
L = lay.build_layouts(yaml.safe_load(open(config_path('session_layouts.yaml'))), board)

def P(x, y): return BW / 2 + x * S, 600 - y * S

def draw(name, out):
    lo = L[name]; st = lo['state']; moves = lo['moves']
    dst = {d: i + 1 for i, (s, d) in enumerate(moves)}
    src = {s: i + 1 for i, (s, d) in enumerate(moves)}
    prev = L[lo['base']]['state'] if lo['base'] else {}
    o = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{BW + PANEL}" height="{H}" '
         f'viewBox="0 0 {BW + PANEL} {H}" font-family="Helvetica,Arial,sans-serif">',
         f'<rect width="{BW + PANEL}" height="{H}" fill="white"/>']
    pts = ' '.join('%.1f,%.1f' % P(*p) for p in board.outline)
    o.append(f'<polygon points="{pts}" fill="#f3e6cf" stroke="#8a6a3a" stroke-width="2"/>')
    for t in board.tags.values():
        pts = ' '.join('%.1f,%.1f' % P(c[0], c[1]) for c in t['corners'])
        tx, ty = P(t['x'], t['y'])
        o.append(f'<polygon points="{pts}" fill="#222"/>')
        o.append(f'<text x="{tx}" y="{ty + 5}" fill="#fff" font-size="13" text-anchor="middle">'
                 f'{t["slot"]} dot{"s" if t["slot"] > 1 else ""}</text>')
    hr, br = 0.015 * S, 0.0127 * S
    for h in range(board.num_holes):
        x, y = P(*board.xy[h])
        o.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{hr:.1f}" fill="#3a3a3a" opacity="0.18"/>')
        if h in dst:
            o.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{br + 6:.1f}" fill="none" stroke="#ff7a00" stroke-width="4"/>')
        if h in src and h not in st:
            o.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{br + 2:.1f}" fill="none" stroke="#ff7a00" '
                     f'stroke-width="2.5" stroke-dasharray="5 4"/>')
        c = st.get(h)
        if c:
            o.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{br:.1f}" fill="{FILL[c]}" stroke="#000" stroke-width="1.3"/>')
            o.append(f'<text x="{x:.1f}" y="{y + 5:.1f}" font-size="14" font-weight="bold" fill="{TEXT[c]}" '
                     f'text-anchor="middle">{h}</text>')
        else:
            o.append(f'<text x="{x:.1f}" y="{y + 4:.1f}" font-size="11" fill="#777" text-anchor="middle">{h}</text>')
        if h in dst or (h in src and h not in st):
            n = dst.get(h) or src.get(h)
            o.append(f'<text x="{x + br + 3:.1f}" y="{y - br + 2:.1f}" font-size="12" font-weight="bold" '
                     f'fill="#c05600">{"#" if h in dst else "from #"}{n}</text>')
    o.append(f'<text x="20" y="36" font-size="24" font-weight="bold">Layout "{name}"</text>')
    o.append(f'<text x="20" y="62" font-size="15">{lo["note"]} ({len(st)} balls)</text>')
    o.append('<text x="20" y="84" font-size="13" fill="#555">Viewed from above: hole 0 at the top, '
             'the 1-dot tag (slot 1, board +x) on the right. Numbers = hole ids.</text>')
    px, py = BW + 10, 120
    def line(txt, size=14, bold=False, col='#000'):
        nonlocal py
        fw = 'bold' if bold else 'normal'
        o.append(f'<text x="{px}" y="{py}" font-size="{size}" font-weight="{fw}" fill="{col}">{txt}</text>')
        py += size + 8
    if moves:
        line(f'Moves from "{lo["base"]}" ({len(moves)})', 17, True)
        line('orange ring = destination, dashed = emptied', 12, col='#c05600')
        py += 4
        for i, (s, d) in enumerate(moves):
            c = prev.get(s) or st.get(d)
            o.append(f'<circle cx="{px + 8}" cy="{py - 5}" r="7" fill="{FILL[c]}" stroke="#000"/>')
            o.append(f'<text x="{px + 22}" y="{py}" font-size="14">{i + 1:>2}.  hole {s} → hole {d}  ({c})</text>')
            py += 22
    else:
        line(f'Place on an empty board ({len(st)})', 17, True)
        py += 4
        if len(st) <= 25:
            for h in sorted(st):
                c = st[h]
                o.append(f'<circle cx="{px + 8}" cy="{py - 5}" r="7" fill="{FILL[c]}" stroke="#000"/>')
                o.append(f'<text x="{px + 22}" y="{py}" font-size="14">hole {h}: {c}</text>')
                py += 22
        else:
            for c in FILL:
                hs = sorted(h for h, v in st.items() if v == c)
                if not hs:
                    continue
                o.append(f'<circle cx="{px + 8}" cy="{py - 5}" r="7" fill="{FILL[c]}" stroke="#000"/>')
                o.append(f'<text x="{px + 22}" y="{py}" font-size="14" font-weight="bold">{c} ({len(hs)})</text>')
                py += 20
                for i in range(0, len(hs), 6):
                    o.append(f'<text x="{px + 22}" y="{py}" font-size="13">{", ".join(map(str, hs[i:i + 6]))}</text>')
                    py += 18
                py += 8
    py += 14
    line('Ball count', 15, True)
    for c in FILL:
        n = sum(1 for v in st.values() if v == c)
        if n:
            o.append(f'<circle cx="{px + 8}" cy="{py - 5}" r="7" fill="{FILL[c]}" stroke="#000"/>')
            o.append(f'<text x="{px + 22}" y="{py}" font-size="14">{c}: {n}</text>')
            py += 22
    o.append('</svg>')
    open(out, 'w').write('\n'.join(o))


TOUCH_HOLES = [60, 64, 56, 0, 120]   # touch_board defaults


def draw_hole_map(out):
    """Every hole id, the touch_board holes highlighted, tags labelled by slot / dots."""
    W, Hh = 1000, 1150
    o = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{Hh}" viewBox="0 0 {W} {Hh}" '
         'font-family="Helvetica,Arial,sans-serif">', f'<rect width="{W}" height="{Hh}" fill="white"/>']
    pts = ' '.join('%.1f,%.1f' % P(*p) for p in board.outline)
    o.append(f'<polygon points="{pts}" fill="#f3e6cf" stroke="#8a6a3a" stroke-width="2"/>')
    cx, cy = P(0, 0)
    o.append(f'<line x1="{cx}" y1="{cy}" x2="{P(0.06, 0)[0]}" y2="{cy}" stroke="#c00" stroke-width="2"/>'
             f'<text x="{P(0.062, 0)[0]}" y="{cy + 4}" fill="#c00" font-size="13">+x</text>')
    o.append(f'<line x1="{cx}" y1="{cy}" x2="{cx}" y2="{P(0, 0.06)[1]}" stroke="#080" stroke-width="2"/>'
             f'<text x="{cx - 8}" y="{P(0, 0.064)[1]}" fill="#080" font-size="13">+y</text>')
    for t in board.tags.values():
        pts = ' '.join('%.1f,%.1f' % P(c[0], c[1]) for c in t['corners'])
        tx, ty = P(t['x'], t['y'])
        o.append(f'<polygon points="{pts}" fill="#222"/>')
        o.append(f'<text x="{tx}" y="{ty - 3}" fill="white" font-size="14" font-weight="bold" '
                 f'text-anchor="middle">tag id {t["id"]}</text>')
        o.append(f'<text x="{tx}" y="{ty + 14}" fill="white" font-size="12" text-anchor="middle">'
                 f'slot {t["slot"]} ({t["slot"]} dot{"s" if t["slot"] > 1 else ""})</text>')
    r = board.pitch * S * 0.36
    for h in range(board.num_holes):
        x, y = P(*board.xy[h])
        on = h in TOUCH_HOLES
        if on:
            o.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{r + 5:.1f}" fill="#ffd400" stroke="#d00" stroke-width="3"/>')
        o.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{r:.1f}" fill="{"#ffd400" if on else "white"}" '
                 'stroke="#555" stroke-width="1.2"/>')
        o.append(f'<text x="{x:.1f}" y="{y + (5 if on else 4):.1f}" font-size="{16 if on else 12}" '
                 f'font-weight="{"bold" if on else "normal"}" fill="{"#a00" if on else "#333"}" '
                 f'text-anchor="middle">{h}</text>')
    o.append('<text x="20" y="34" font-size="22" font-weight="bold">Board hole map, viewed from above (board frame)</text>')
    o.append('<text x="20" y="60" font-size="15">touch_board default order: 60 (centre), 64, 56, 0, 120. '
             'Highlighted in yellow.</text>')
    o.append('<text x="20" y="82" font-size="15">Origin = centre hole 60. +x points toward the slot-1 tag '
             '(1 engraved dot).</text>')
    y0 = Hh - 130
    o.append(f'<text x="20" y="{y0}" font-size="15" font-weight="bold">Touch holes (board x, y in m)</text>')
    for i, k in enumerate(TOUCH_HOLES):
        x, y = board.xy[k]
        o.append(f'<text x="20" y="{y0 + 22 * (i + 1)}" font-size="14">{i + 1}. hole {k:>3}: '
                 f'({x:+.3f}, {y:+.3f})</text>')
    o.append('</svg>')
    open(out, 'w').write('\n'.join(o))


def main():
    """Regenerate every figure; run after changing the DXF, board config or session_layouts.yaml."""
    out_dir = os.path.join(ROOT, 'docs')
    os.makedirs(os.path.join(out_dir, 'layouts'), exist_ok=True)
    draw_hole_map(os.path.join(out_dir, 'board_hole_map.svg'))
    print('wrote docs/board_hole_map.svg')
    for name in L:
        if name == 'empty':
            continue
        draw(name, os.path.join(out_dir, 'layouts', f'{name}.svg'))
        print(f'wrote docs/layouts/{name}.svg')


if __name__ == '__main__':
    main()
