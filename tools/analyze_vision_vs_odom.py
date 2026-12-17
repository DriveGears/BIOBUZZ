"""Offline: robot pose from tag angles (TagAngleLog) vs odometry, per frame.

Usage: python3 -I tools/analyze_vision_vs_odom.py <loop.csv> <start_x> <start_y> <out.json> [turret_offset_deg]
Real start pose of the robot centre in Pedro frame (heading 0 = facing blue). turret_offset_deg
corrects a wrong turret zero (e.g. -96 for 20261217_150201: START pressed with the turret turned).
First used 2026-12-17 (decision 0003): median 6.6 in after the zero fix. Odometry assumes (56, 8, 0);
its path is shifted by (start - (56, 8)).
Mirrors HiveTagMap.java (Pedro frame) and the turret code's conventions:
robot-relative bearing = tx + ticks/(AIM_DIRECTION_SIGN*TICKS_PER_DEGREE), positive = right,
field angle = heading - bearing.
"""
import csv, json, math, statistics as st, sys

CAM_H, PITCH = 15.0, math.radians(35.0)
TPD, AIM_SIGN = 1.77, 1.0
PIVOT_FWD, PIVOT_LEFT = 0.0, 0.0          # OdometryConfig.TURRET_PIVOT_*
ODO_START = (56.0, 8.0)
TURRET_OFFSET_DEG = float(sys.argv[5]) if len(sys.argv) > 5 else 0.0

# --- Mirror of HiveTagMap.java (Pedro frame, practice-field layout): keep in sync ---
C, PIV_H, SPACING, HALF = 72.0, 43.95, 25.5, 42.91 / 2
TILT = math.radians(30.0)
BELOW = ((PIV_H - 30.6) - HALF * math.sin(TILT)) / math.cos(TILT)
FROM_PIV = HALF - (9.938 - 2.75)
OFFS = [-6.5, -2.75, 2.75, 6.5]

def far(i): return 34 <= i <= 41
def red(i): return 30 <= i <= 37

def tag_pos(i, far_up):
    idx = (i - 30) % 4
    hx = C + (-1 if red(i) else 1) * SPACING / 2
    x = hx + (-1 if far(i) else 1) * OFFS[idx]
    a = TILT if far_up else -TILT
    y0, z0 = (1 if far(i) else -1) * FROM_PIV, -BELOW
    return x, C + y0 * math.cos(a) - z0 * math.sin(a), PIV_H + y0 * math.sin(a) + z0 * math.cos(a)

def f(r, k):
    try: return float(r[k])
    except (KeyError, ValueError): return float('nan')

def camera_from_tag(tx, ty, tag):
    """Horizontal camera position given one tag's angles; returns (x, y, bearing_cam_deg) or None."""
    rx, ry = math.tan(math.radians(tx)), math.tan(math.radians(ty))
    fwd = math.cos(PITCH) - ry * math.sin(PITCH)
    up = math.sin(PITCH) + ry * math.cos(PITCH)
    dz = tag[2] - CAM_H
    if up <= 0.02 or dz <= 0: return None
    t = dz / up
    return fwd * t, rx * t  # forward, right (camera yaw frame), inches

def main(path, sx, sy, out):
    rows = list(csv.DictReader(open(path)))
    dx, dy = sx - ODO_START[0], sy - ODO_START[1]
    res = []
    for r in rows:
        if r.get('vis_new_frame') != '1' or f(r, 'vis_tag0_id') < 0: continue
        h = f(r, 'odo_heading_deg'); ticks = f(r, 'vis_ticks_at_capture')
        if not (math.isfinite(h) and math.isfinite(ticks)): continue
        turret = ticks / (AIM_SIGN * TPD) + TURRET_OFFSET_DEG
        ox, oy = f(r, 'odo_x_in') + dx, f(r, 'odo_y_in') + dy
        best = None
        for far_up in (True, False):
            pts = []
            for k in range(4):
                i = int(f(r, f'vis_tag{k}_id'))
                if not 30 <= i <= 45: continue
                tag = tag_pos(i, far_up)
                c = camera_from_tag(f(r, f'vis_tag{k}_tx_deg'), f(r, f'vis_tag{k}_ty_deg'), tag)
                if c is None: continue
                fwd, right = c
                bearing = turret + math.degrees(math.atan2(right, fwd))
                a = math.radians(h - bearing)
                rng = math.hypot(fwd, right)
                cx, cy = tag[0] - rng * math.cos(a), tag[1] - rng * math.sin(a)
                hr = math.radians(h)
                px = cx - (PIVOT_FWD * math.cos(hr) - PIVOT_LEFT * math.sin(hr))
                py = cy - (PIVOT_FWD * math.sin(hr) + PIVOT_LEFT * math.cos(hr))
                pts.append((px, py, i))
            if not pts: continue
            vx = st.median(p[0] for p in pts); vy = st.median(p[1] for p in pts)
            spread = max(math.hypot(p[0] - vx, p[1] - vy) for p in pts)
            err = math.hypot(vx - ox, vy - oy)
            cand = (err, far_up, vx, vy, spread, [p[2] for p in pts])
            if best is None or cand[0] < best[0]: best = cand
        if best is None: continue
        err, far_up, vx, vy, spread, ids = best
        res.append(dict(t=round(f(r, 't_ms') / 1000, 3), ox=round(ox, 2), oy=round(oy, 2), h=round(h, 1),
                        vx=round(vx, 2), vy=round(vy, 2), err=round(err, 2), spread=round(spread, 2),
                        far_up=far_up, ids=ids, speed=round(f(r, 'odo_speed'), 1),
                        hdg_rate=round(f(r, 'odo_heading_rate'), 1)))
    json.dump(res, open(out, 'w'))
    if not res: print('no frames'); return
    e = sorted(x['err'] for x in res)
    still = sorted(x['err'] for x in res if x['speed'] < 3 and abs(x['hdg_rate']) < 10)
    print(f"frames {len(res)}  vision-odo distance median {st.median(e):.1f} in  p90 {e[len(e)*9//10]:.1f}")
    if still: print(f"standing still: n={len(still)} median {st.median(still):.1f} in  p90 {still[len(still)*9//10]:.1f}")
    ex = st.median(x['vx'] - x['ox'] for x in res); ey = st.median(x['vy'] - x['oy'] for x in res)
    print(f"median offset vision-odo: ({ex:+.1f}, {ey:+.1f}) in")
    n = len(res)
    for q in range(4):
        s = res[q * n // 4:(q + 1) * n // 4]
        print(f"  quarter {q+1} t {s[0]['t']:.0f}-{s[-1]['t']:.0f}s: offset ({st.median(x['vx']-x['ox'] for x in s):+.1f}, "
              f"{st.median(x['vy']-x['oy'] for x in s):+.1f}) median dist {st.median(x['err'] for x in s):.1f}")
    print("tip state chosen far_up:", sum(x['far_up'] for x in res), "/", n)

if __name__ == '__main__':
    main(sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), sys.argv[4])
