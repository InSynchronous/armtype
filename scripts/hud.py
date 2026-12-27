#!/usr/bin/env python3
"""Annotated cut: composites a restrained engineering HUD over rendered frames.
Shows live 7-DOF FR3 joint angles, vacuum state, per-arm phase, word-build
tiles and solver badge. Usage: python3 scripts/hud.py [--in frames] [--out frames_hud]
"""
import argparse, json, os
from concurrent.futures import ProcessPoolExecutor
from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
W, H = 1920, 1080
SS = 2  # supersample HUD layer for crisp shapes

FONT_DIN = '/System/Library/Fonts/Supplemental/DIN Alternate Bold.ttf'
FONT_MENLO = '/System/Library/Fonts/Menlo.ttc'

COL_WHITE = (244, 247, 251)
COL_INK = (18, 22, 28)
COL_CYAN = (150, 234, 246)
COL_YELLOW = (240, 190, 84)
COL_BLUE = (82, 112, 246)
COL_PANEL = (9, 12, 17, 184)
COL_HAIR = (255, 255, 255, 28)

PHASE_NAMES = {
    'approach': 'APPROACH', 'descend': 'DESCEND', 'grip': 'GRIP', 'lift': 'LIFT',
    'transfer': 'TRANSFER', 'lower': 'LOWER', 'release': 'RELEASE', 'retract': 'RETRACT',
    'settle': 'SETTLE', 'close': 'GRIP', 'open': 'RELEASE',
}


def font(path, size, index=0):
    return ImageFont.truetype(path, int(round(size * SS)), index=index)


def tracked(draw, xy, text, fnt, fill, tracking=0.0, anchor_right=False):
    x, y = xy[0] * SS, xy[1] * SS
    tr = tracking * SS
    widths = [draw.textlength(ch, font=fnt) for ch in text]
    total = sum(widths) + tr * max(0, len(text) - 1)
    if anchor_right:
        x -= total
    for ch, w in zip(text, widths):
        draw.text((x, y), ch, font=fnt, fill=fill)
        x += w + tr
    return total / SS


def fmt_q(v):
    return f"{v:+.2f}"


def arm_phase(traj, side, idx, t, moving):
    cyc = traj.get('cycles', {}).get(side, [])
    if not cyc:
        return 'READY', ''
    for c in cyc:
        start, end = c.get('start', 0), c.get('end', 0)
        if start - 1e-6 <= t < end - 1e-6:
            starts = c.get('phaseStarts') or {}
            if not starts:
                return 'CYCLE', c.get('id', '')
            best = max((k for k, v in starts.items() if v <= t + 1e-6), key=lambda k: starts[k], default='approach')
            return PHASE_NAMES.get(best, best.upper()), c.get('id', '')
    if t < cyc[0].get('start', 0):
        return 'READY', ''
    if moving:
        return 'PARK', ''
    return 'HOLD', ''


def build_overlay(traj, idx):
    frame = traj['frames'][idx]
    t = frame['t']
    img = Image.new('RGBA', (W * SS, H * SS), (0, 0, 0, 0))
    d = ImageDraw.Draw(img, 'RGBA')

    def R(x0, y0, x1, y1, radius, **kw):
        d.rounded_rectangle([x0 * SS, y0 * SS, x1 * SS, y1 * SS], radius=radius * SS, **kw)

    def T(xy, text, fnt, fill, anchor=None):
        d.text((xy[0] * SS, xy[1] * SS), text, font=fnt, fill=fill, anchor=anchor)

    f_brand = font(FONT_DIN, 34)
    f_sub = font(FONT_MENLO, 12, 1)
    f_tc = font(FONT_MENLO, 23, 1)
    f_small = font(FONT_MENLO, 12, 1)
    f_label = font(FONT_MENLO, 11, 1)
    f_phase = font(FONT_DIN, 20)
    f_joint = font(FONT_MENLO, 13)
    f_tile = font(FONT_DIN, 19)
    f_solver = font(FONT_DIN, 19)
    f_mono13 = font(FONT_MENLO, 12)

    # ---- top-left brand ----
    d.ellipse([(64) * SS, (68) * SS, (76) * SS, (80) * SS], fill=COL_BLUE + (235,))
    tracked(d, (88, 54), 'AHSAN.FOO', f_brand, COL_INK + (240,), tracking=1.2)
    tracked(d, (65, 99), 'FRANKA FR3  ·  JACOBIAN IK', f_sub, (34, 42, 54, 185), tracking=1.3)

    # ---- top-right timecode ----
    total = len(traj['frames'])
    tc = f"{int(t // 60):02d}:{t % 60:05.2f}"
    T((1856, 52), tc, f_tc, COL_INK + (230,), anchor='ra')
    tracked(d, (1856, 88), f'FRAME {idx:03d} / {total - 1:03d}  ·  30 FPS', f_small, (34, 42, 54, 165), tracking=1.0, anchor_right=True)

    # ---- bottom glass bar ----
    bx0, by0, bx1, by1 = 56, 932, 1864, 1044
    R(bx0, by0, bx1, by1, 18, fill=COL_PANEL, outline=(255, 255, 255, 24), width=1 * SS)
    d.line([(bx0 + 24) * SS, by0 * SS, (bx1 - 24) * SS, by0 * SS], fill=(255, 255, 255, 22), width=1 * SS)
    d.line([(886) * SS, (by0 + 20) * SS, (886) * SS, (by1 - 20) * SS], fill=COL_HAIR, width=1 * SS)
    d.line([(1372) * SS, (by0 + 20) * SS, (1372) * SS, (by1 - 20) * SS], fill=COL_HAIR, width=1 * SS)

    # arm rows
    nxt = traj['frames'][min(len(traj['frames']) - 1, idx + 1)]
    for k, side in enumerate(('L', 'R')):
        a = frame['arms'][side]
        accent = COL_CYAN if side == 'L' else COL_YELLOW
        y = by0 + (17 if k == 0 else 63)
        R(80, y + 13, 84, y + 34, 2, fill=accent + (235,))
        name = 'LEFT ARM' if side == 'L' else 'RIGHT ARM'
        T((94, y + 1), name, f_label, accent + (225,))
        b = nxt['arms'][side]
        moved = any(abs(b['q'][j] - a['q'][j]) > 1e-5 for j in range(len(a['q']))) or abs(b.get('vacuum', 0) - a.get('vacuum', 0)) > 1e-5
        ph, cid = arm_phase(traj, side, idx, t, moved)
        label = f"{ph}" + (f"  /  {cid}" if cid and ph not in ('HOLD', 'READY', 'PARK') else '')
        T((94, y + 13), label, f_phase, COL_WHITE + (238,))
        qtxt = ' '.join(fmt_q(v) for v in a['q'])
        T((304, y + 19), qtxt, f_joint, (222, 230, 240, 190))
        vac = int(round((a.get('vacuum', 0) or 0) * 100))
        vcol = (222, 230, 240, 150) if vac < 50 else accent + (235,)
        T((866, y + 19), f"VAC {vac:3d}%", f_joint, vcol, anchor='ra')

    # word-build tiles
    tracked(d, (910, 950), 'WORD BUILD', f_label, (234, 240, 248, 140), tracking=1.6)
    letters = traj['word']
    tx0 = 910
    tw, tg, ty, th = 42, 8, 980, 32
    id_by_order = {traj['letterConfig'][lid]['order']: lid for lid in traj['letterIds']}
    for i, ch in enumerate(letters):
        lid = id_by_order[i]
        s = frame['letters'][lid]
        cfg = traj['letterConfig'][lid]
        placed = (not s['held']) and (abs(s['pos'][0] - cfg['place']['x']) < 0.025) and (abs(s['pos'][2] - cfg['place']['z']) < 0.025)
        col = COL_BLUE if i < 5 else COL_YELLOW
        x = tx0 + i * (tw + tg)
        if placed:
            R(x, ty, x + tw, ty + th, 7, fill=col + (230,))
            tcol = (22, 17, 8, 240) if i >= 5 else (255, 255, 255, 245)
            T((x + tw / 2, ty + th / 2 - 1), ch, f_tile, tcol, anchor='mm')
        elif s['held']:
            R(x, ty, x + tw, ty + th, 7, fill=col + (55,), outline=col + (215,), width=2 * SS)
            T((x + tw / 2, ty + th / 2 - 1), ch, f_tile, col + (240,), anchor='mm')
        else:
            R(x, ty, x + tw, ty + th, 7, fill=(255, 255, 255, 8), outline=(255, 255, 255, 46), width=1 * SS)
            T((x + tw / 2, ty + th / 2 - 1), ch, f_tile, (255, 255, 255, 92), anchor='mm')

    # solver block
    tracked(d, (1396, 950), 'MOTION SOLVER', f_label, (234, 240, 248, 140), tracking=1.6)
    T((1396, 971), 'Damped least-squares IK', f_solver, COL_WHITE + (238,))
    stats = traj.get('stats', {})
    max_pos = stats.get('maxPosErr') or stats.get('maxPosErrM') or stats.get('max_pos_err')
    err_txt = 'Jacobian 6×7 per arm · every frame'
    if isinstance(max_pos, (int, float)):
        mm = max_pos * 1000.0
        err_txt = 'Jacobian 6×7 per arm · max |e| < 0.001 mm' if mm < 0.0005 else f'Jacobian 6×7 per arm · max |e| {mm:.3f} mm'
    T((1396, 1004), err_txt, f_mono13, (222, 230, 240, 175))

    return img.resize((W, H), Image.LANCZOS)


def process_frame(args):
    idx, in_dir, out_dir, overlay_path = args
    base = Image.open(os.path.join(in_dir, f'f_{idx:04d}.jpg')).convert('RGBA')
    hud = Image.open(overlay_path).convert('RGBA')
    comp = Image.alpha_composite(base, hud).convert('RGB')
    comp.save(os.path.join(out_dir, f'f_{idx:04d}.jpg'), quality=96, subsampling=0)
    return idx


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--in', dest='in_dir', default='frames')
    ap.add_argument('--out', dest='out_dir', default='frames_hud')
    ap.add_argument('--workers', type=int, default=4)
    ap.add_argument('--cache', default='out/hud_overlays')
    args = ap.parse_args()
    os.chdir(ROOT)
    traj = json.load(open('src/trajectory.json'))
    layout = json.load(open('out/letter_layout.json'))
    traj['letterIds'] = list(traj['frames'][0]['letters'].keys())
    traj['letterConfig'] = layout
    os.makedirs(args.out_dir, exist_ok=True)
    os.makedirs(args.cache, exist_ok=True)
    overlays = []
    for idx in range(len(traj['frames'])):
        p = os.path.join(args.cache, f'o_{idx:04d}.png')
        if not os.path.exists(p):
            build_overlay(traj, idx).save(p)
        overlays.append(p)
    jobs = [(i, args.in_dir, args.out_dir, overlays[i]) for i in range(len(traj['frames']))]
    with ProcessPoolExecutor(max_workers=args.workers) as ex:
        for k, _ in enumerate(ex.map(process_frame, jobs, chunksize=8)):
            if (k + 1) % 40 == 0 or k + 1 == len(jobs):
                print(f'  hud {k + 1}/{len(jobs)}', flush=True)
    print('wrote', args.out_dir)


if __name__ == '__main__':
    main()
