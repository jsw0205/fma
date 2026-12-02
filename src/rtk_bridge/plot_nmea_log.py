import csv
import math
import re

LOG_FILE = "pygpsdata-20260703165206.log"
CSV_FILE = "nmea_parsed.csv"
SVG_FILE = "nmea_scatter.svg"

gga_re = re.compile(r"\$GNGGA,([^,]*),([^,]*),([NS]),([^,]*),([EW]),(\d),")

def nmea_to_deg(value, hemi, is_lon=False):
    if not value:
        return None

    deg_len = 3 if is_lon else 2
    deg = int(value[:deg_len])
    minute = float(value[deg_len:])
    out = deg + minute / 60.0

    if hemi in ("S", "W"):
        out = -out

    return out

points = []

with open(LOG_FILE, "r", encoding="utf-8", errors="ignore") as f:
    for line in f:
        m = gga_re.search(line)
        if not m:
            continue

        t, lat_raw, ns, lon_raw, ew, quality = m.groups()

        lat = nmea_to_deg(lat_raw, ns, is_lon=False)
        lon = nmea_to_deg(lon_raw, ew, is_lon=True)

        if lat is None or lon is None:
            continue

        points.append((t, lat, lon, int(quality)))

if not points:
    raise RuntimeError("GGA 좌표를 못 찾음")

lat0 = sum(p[1] for p in points) / len(points)
lon0 = sum(p[2] for p in points) / len(points)

m_per_deg_lat = 111320.0
m_per_deg_lon = 111320.0 * math.cos(math.radians(lat0))

rows = []
for i, (t, lat, lon, quality) in enumerate(points):
    east_cm = (lon - lon0) * m_per_deg_lon * 100.0
    north_cm = (lat - lat0) * m_per_deg_lat * 100.0
    rows.append((i, t, lat, lon, east_cm, north_cm, quality))

with open(CSV_FILE, "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["index", "time", "lat", "lon", "east_cm", "north_cm", "quality"])
    w.writerows(rows)

east_vals = [r[4] for r in rows]
north_vals = [r[5] for r in rows]

print("samples:", len(rows))
print("mean lat/lon:", lat0, lon0)
print("east cm min/max:", min(east_vals), max(east_vals))
print("north cm min/max:", min(north_vals), max(north_vals))
print("quality counts:", {q: sum(1 for r in rows if r[6] == q) for q in sorted(set(r[6] for r in rows))})

# ---------------------------------------------------------------------------
# 통계 (RTK Fixed 샘플 기준)
# ---------------------------------------------------------------------------
fixed = [r for r in rows if r[6] == 4]
radii = sorted(math.hypot(r[4], r[5]) for r in fixed)


def percentile(sorted_vals, q):
    if not sorted_vals:
        return 0.0
    return sorted_vals[min(len(sorted_vals) - 1, int(len(sorted_vals) * q))]


rms = math.sqrt(sum(v * v for v in radii) / len(radii)) if radii else 0.0
cep50 = percentile(radii, 0.50)
p95 = percentile(radii, 0.95)
rmax = radii[-1] if radii else 0.0
fix_rate = 100.0 * len(fixed) / len(rows)

print(f"fix rate: {fix_rate:.1f}% ({len(fixed)}/{len(rows)})")
print(f"RMS {rms:.1f} cm / CEP50 {cep50:.1f} cm / 95% {p95:.1f} cm / max {rmax:.1f} cm")

# 같은 좌표에 몇 개가 겹쳐 찍혔는지.
# NMEA GGA는 분(minute) 소수 5자리라 위도 방향 해상도가 약 1.85 cm다.
# 지터가 수 cm뿐이면 샘플이 격자 몇 점에 몰려서, 그냥 찍으면 모두 겹쳐
# 보인다. 그래서 겹친 개수를 점 크기로 표시한다.
stacks = {}
for r in rows:
    key = (round(r[4], 2), round(r[5], 2), r[6])
    stacks[key] = stacks.get(key, 0) + 1
max_stack = max(stacks.values())
print(f"distinct grid points: {len(stacks)} (max {max_stack} samples on one point)")

# ---------------------------------------------------------------------------
# SVG 산점도 생성
# ---------------------------------------------------------------------------
W, H = 860, 820
PAD_L, PAD_R, PAD_T, PAD_B = 85, 35, 55, 95

min_x, max_x = min(east_vals), max(east_vals)
min_y, max_y = min(north_vals), max(north_vals)

# 기준점(평균 위치)이 그림 한가운데 오도록 0 중심으로 잡는다.
cx = cy = 0.0
reach = max(abs(min_x), abs(max_x), abs(min_y), abs(max_y), 1e-9)
span = reach * 2 * 1.2  # 눈금 여유

plot_w = W - PAD_L - PAD_R
plot_h = H - PAD_T - PAD_B
scale = min(plot_w, plot_h) / span  # 가로세로 같은 축척 (원이 원으로 보이게)
ox = PAD_L + plot_w / 2
oy = PAD_T + plot_h / 2


def map_x(x):
    return ox + (x - cx) * scale


def map_y(y):
    return oy - (y - cy) * scale


def nice_step(raw):
    """사람이 읽기 좋은 눈금 간격."""
    exp = math.floor(math.log10(raw)) if raw > 0 else 0
    base = raw / (10 ** exp)
    for cand in (1.0, 2.0, 2.5, 5.0, 10.0):
        if base <= cand:
            return cand * (10 ** exp)
    return 10.0 ** (exp + 1)


step = nice_step(span / 6.0)


def ticks(center, half):
    out, k = [], 0
    while True:
        v = round(center / step) * step + k * step
        if v - center > half:
            break
        out.append(v)
        k += 1
    k = -1
    while True:
        v = round(center / step) * step + k * step
        if center - v > half:
            break
        out.append(v)
        k -= 1
    return sorted(out)


def fmt(v):
    v = 0.0 if abs(v) < 1e-9 else v
    return f"{v:g}"


parts = []
half_x = (plot_w / 2) / scale
half_y = (plot_h / 2) / scale

# 격자선 + 눈금 숫자
for v in ticks(cx, half_x):
    px = map_x(v)
    parts.append(f'<line x1="{px:.1f}" y1="{PAD_T}" x2="{px:.1f}" y2="{H-PAD_B}" '
                 f'stroke="#e6e6e6"/>')
    parts.append(f'<line x1="{px:.1f}" y1="{H-PAD_B}" x2="{px:.1f}" y2="{H-PAD_B+5}" '
                 f'stroke="#333"/>')
    parts.append(f'<text x="{px:.1f}" y="{H-PAD_B+20}" text-anchor="middle" '
                 f'font-size="13" fill="#333">{fmt(v)}</text>')

for v in ticks(cy, half_y):
    py = map_y(v)
    parts.append(f'<line x1="{PAD_L}" y1="{py:.1f}" x2="{W-PAD_R}" y2="{py:.1f}" '
                 f'stroke="#e6e6e6"/>')
    parts.append(f'<line x1="{PAD_L-5}" y1="{py:.1f}" x2="{PAD_L}" y2="{py:.1f}" '
                 f'stroke="#333"/>')
    parts.append(f'<text x="{PAD_L-10}" y="{py+4:.1f}" text-anchor="end" '
                 f'font-size="13" fill="#333">{fmt(v)}</text>')

# 평균 위치 기준선
parts.append(f'<line x1="{map_x(0):.1f}" y1="{PAD_T}" x2="{map_x(0):.1f}" '
             f'y2="{H-PAD_B}" stroke="#bbb" stroke-dasharray="3,3"/>')
parts.append(f'<line x1="{PAD_L}" y1="{map_y(0):.1f}" x2="{W-PAD_R}" '
             f'y2="{map_y(0):.1f}" stroke="#bbb" stroke-dasharray="3,3"/>')

# CEP50 / 95% 원
for rad, color, label in ((cep50, "#2ca02c", "CEP50"), (p95, "#d62728", "95%")):
    parts.append(f'<circle cx="{map_x(0):.1f}" cy="{map_y(0):.1f}" '
                 f'r="{rad*scale:.1f}" fill="none" stroke="{color}" '
                 f'stroke-width="1.5" stroke-dasharray="5,4"/>')
    parts.append(f'<text x="{map_x(0)+rad*scale+4:.1f}" y="{map_y(0)-4:.1f}" '
                 f'font-size="12" fill="{color}">{label} {rad:.1f} cm</text>')

# 점: 겹친 개수에 비례한 크기
for (x, y, q), cnt in sorted(stacks.items(), key=lambda kv: -kv[1]):
    r = 3.0 + 7.0 * math.sqrt(cnt / max_stack)
    color = "#1f77b4" if q == 4 else "#ff7f0e"
    parts.append(f'<circle cx="{map_x(x):.1f}" cy="{map_y(y):.1f}" r="{r:.1f}" '
                 f'fill="{color}" opacity="0.55"/>')

# 점 크기 범례
lx, ly = W - PAD_R - 150, PAD_T + 18
parts.append(f'<text x="{lx}" y="{ly-8}" font-size="11" fill="#555">'
             f'점 크기 = 같은 좌표 샘플 수</text>')
for i, frac in enumerate((1.0, 0.5, 0.1)):
    cnt = max(1, int(max_stack * frac))
    r = 3.0 + 7.0 * math.sqrt(cnt / max_stack)
    parts.append(f'<circle cx="{lx+10}" cy="{ly+10+i*24}" r="{r:.1f}" '
                 f'fill="#1f77b4" opacity="0.55"/>')
    parts.append(f'<text x="{lx+28}" y="{ly+14+i*24}" font-size="11" '
                 f'fill="#555">{cnt}</text>')

stat_lines = [
    f"샘플 {len(rows)}개 · RTK Fixed(quality 4) {fix_rate:.0f}%",
    f"수평 오차  RMS {rms:.1f} cm · 중앙값 {cep50:.1f} cm · 95% {p95:.1f} cm · 최대 {rmax:.1f} cm",
    f"점이 격자에 몰린 것은 NMEA GGA 좌표가 분 소수 5자리(위도 약 1.85 cm)이기 때문",
]
for i, line in enumerate(stat_lines):
    parts.append(f'<text x="{PAD_L}" y="{H-42+i*15}" font-size="12" '
                 f'fill="#333">{line}</text>')

svg = f"""<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" \
viewBox="0 0 {W} {H}" font-family="DejaVu Sans, Noto Sans KR, sans-serif">
<rect width="100%" height="100%" fill="white"/>
<text x="{W/2}" y="30" text-anchor="middle" font-size="19" font-weight="bold">\
RTK Fixed 정지 상태 위치 지터 (u-blox ZED-F9P)</text>
{chr(10).join(parts)}
<rect x="{PAD_L}" y="{PAD_T}" width="{plot_w}" height="{plot_h}" fill="none" stroke="#333"/>
<text x="{PAD_L+plot_w/2}" y="{H-PAD_B+45}" text-anchor="middle" font-size="14">\
동서 방향 오차 (cm)</text>
<text x="22" y="{PAD_T+plot_h/2}" text-anchor="middle" font-size="14" \
transform="rotate(-90 22 {PAD_T+plot_h/2})">남북 방향 오차 (cm)</text>
</svg>
"""

with open(SVG_FILE, "w", encoding="utf-8") as f:
    f.write(svg)

print("csv:", CSV_FILE)
print("svg:", SVG_FILE)
