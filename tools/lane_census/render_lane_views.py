"""Lane census evidence views: the census geometry dump (--geom-out; new = solved lane profile as served, old = encoding-10 resolve)
over DOP20. A way that lies in several components is drawn once: F + sum over the components (N_c - F_c) (ROADS R-0).
R4: the new view draws the marking runs (M lines) on the lane boundaries and hatches only the gore areas the table hatches (MG).
usage: py -I render_lane_views.py geom.txt dopidx.json outdir sites_json"""
import io, json, sys, zipfile, math
from PIL import Image, ImageDraw, ImageFont

Image.MAX_IMAGE_PIXELS = None
geom, idxf, out = sys.argv[1], sys.argv[2], sys.argv[3]
DOPDIR = r"S:\claude_code\geo2map_data\downloads\hvbg_dop20"
didx = {k.lower(): v for k, v in json.load(open(idxf)).items()}

comps, notes, ways, newb, oldw, oldb = {}, [], {}, {}, {}, {}
gores = []
marks = {}      # R4: way -> {(boundary, from_m, to_m, kind)}
gore_hatch = {} # R4: (node, secondary way) -> hatched
way_comp = {}
freeb = {}
for l in open(geom):
    t = l.split()
    if t[0] == 'C': comps[t[1]] = dict(fb=t[2], fm=t[3], x=float(t[4]), y=float(t[5]))
    elif t[0] == 'P': notes.append(dict(comp=t[1], node=t[2], sec=t[3], x=float(t[4]), y=float(t[5]), jn=t[6]))
    elif t[0] == 'W':
        cur = t[1]; ways[(cur, t[2])] = [tuple(map(int, k.split(':'))) for k in t[5:]]
    elif t[0] == 'N':
        newb.setdefault((cur, t[1]), []).append((float(t[3]), [tuple(map(float, p.split(','))) for p in t[4:]]))
    elif t[0] == 'F':
        freeb.setdefault((cur, t[1]), {})[float(t[3])] = [tuple(map(float, p.split(','))) for p in t[4:]]
    elif t[0] == 'G':
        gores.append((t[1], [tuple(map(float, p.split(','))) for p in t[4:]], (t[2], t[3])))
    elif t[0] == 'M':
        marks.setdefault(t[1], set()).add((int(t[2]), float(t[3]), float(t[4]), t[5]))
    elif t[0] == 'MG':
        gore_hatch[(t[1], t[2])] = t[4] == '1'
    elif t[0] == 'OW':
        cur = t[1]; nb = int(t[5]); oldw[(cur, t[2], t[3])] = [tuple(map(int, k.split(':'))) for k in t[6:6 + nb]]
    elif t[0] == 'O':
        oldb.setdefault((cur, t[1], t[2]), []).append((float(t[3]), [tuple(map(float, p.split(','))) for p in t[4:]]))

PAL = [(230, 25, 75), (60, 180, 75), (0, 130, 200), (245, 130, 48), (145, 30, 180), (70, 240, 240), (240, 50, 230), (210, 245, 60)]
GREY = (150, 150, 150)
GORE_APART_M = 0.05   # drawing only: a gore outline is drawn where its two edges are more than this apart
MSTYLE = {'broken': ((255, 255, 255), 2, 6, 12), 'block': ((0, 230, 255), 4, 3, 3), 'centre': ((255, 140, 0), 2, 6, 12),
          'solid': ((255, 255, 255), 3, 0, 0), 'solid_broken': ((255, 0, 200), 3, 0, 0), 'broken_solid': ((255, 0, 200), 3, 4, 4)}
tiles = {}
def tile(e, n):
    k = (e, n)
    if k not in tiles:
        name = f"dop20_32_{e}_{n}_1_he.jpg"
        z = didx.get(name)
        if z is None: tiles[k] = None
        else:
            zf = zipfile.ZipFile(DOPDIR + "\\" + z)
            real = [m for m in zf.namelist() if m.lower() == name][0]
            tiles[k] = Image.open(io.BytesIO(zf.read(real))).convert('RGB')
    return tiles[k]

def dop(E, N, half):
    """crop 2*half m square at 0.2 m/px from the mosaic"""
    px = int(round(2 * half / 0.2))
    img = Image.new('RGB', (px, px), (40, 40, 40))
    x0, y1 = E - half, N + half
    for te in range(int(math.floor((E - half) / 1000)), int(math.floor((E + half) / 1000)) + 1):
        for tn in range(int(math.floor((N - half) / 1000)), int(math.floor((N + half) / 1000)) + 1):
            t = tile(te, tn)
            if t is None: continue
            # tile top-left world = (te*1000, (tn+1)*1000), 5000 px
            ox = int(round((te * 1000 - x0) / 0.2)); oy = int(round((y1 - (tn + 1) * 1000) / 0.2))
            img.paste(t, (ox, oy))
    return img

try: font = ImageFont.truetype("arial.ttf", 16); small = ImageFont.truetype("arial.ttf", 12)
except Exception: font = small = ImageFont.load_default()

def draw(E, N, half, size, which, title, path, dim=0.45):
    base = dop(E, N, half).resize((size, size), Image.LANCZOS)
    plain = base.copy()
    base = Image.blend(base, Image.new('RGB', base.size, (255, 255, 255)), dim)
    ov = Image.new('RGBA', base.size, (0, 0, 0, 0)); d = ImageDraw.Draw(ov)
    sc = size / (2 * half)
    P = lambda p: ((p[0] - (E - half)) * sc, ((N + half) - p[1]) * sc)
    inside = lambda pts: any(E - half - 20 < p[0] < E + half + 20 and N - half - 20 < p[1] < N + half + 20 for p in pts)
    if which == 'new':
        # R-0: a way that lies in several components is dumped once per component, each over its whole length with only that
        # component's parts. Draw it once: served = F + sum over components (N_c - F_c).
        byway = {}
        for w in newb:
            if w in ways: byway.setdefault(w[1], []).append(w)
        items = []
        for wid, keys in byway.items():
            if len(keys) == 1: items.append((keys[0], ways[keys[0]], newb[keys[0]])); continue
            keys.sort(key=lambda k: (comps.get(k[0], {}).get('fb', 'none') == 'none', k)); k0 = keys[0]
            comb = []; nd = {k: dict(newb[k]) for k in keys}
            for st, pts in sorted(newb[k0]):
                acc = [list(p) for p in freeb[k0][st]]
                for k in keys:
                    nk = nd[k]; fk = freeb[k]
                    if st not in nk or st not in fk: continue
                    for i, (a, b) in enumerate(zip(nk[st], fk[st])): acc[i][0] += a[0] - b[0]; acc[i][1] += a[1] - b[1]
                comb.append((st, [tuple(p) for p in acc]))
            items.append(((k0[0], wid, '+'.join(k[0] for k in keys[1:])), ways[k0], comb))
    else: items = [(k, oldw[k], oldb[k]) for k in oldb if k in oldw]
    edges = []
    home = {}
    labels = {}
    for key, kinds, samples in items:
        comp = key[0]; fb = comps.get(comp, {}).get('fb', 'none')
        samples.sort()
        if not any(inside(s[1]) for s in samples): continue
        lane = 0; colors = []
        for kd, counted in kinds:
            if counted: colors.append(PAL[lane % len(PAL)]); lane += 1
            else: colors.append(GREY)
        ecol = (255, 0, 0, 255) if fb != 'none' and which == 'new' else (20, 20, 20, 255)
        for (sa, a), (sb, b) in zip(samples, samples[1:]):
            if not (inside(a) or inside(b)): continue
            for i, c in enumerate(colors):
                quad = [P(a[i]), P(a[i + 1]), P(b[i + 1]), P(b[i])]
                fill = c
                if fb != 'none' and which == 'new': fill = tuple(int(0.55 * v + 0.45 * w) for v, w in zip(c, (255, 0, 0)))
                d.polygon(quad, fill=fill + (120,))
                edges.append((quad, ecol))
        mid = samples[len(samples) // 2][1]
        labels[key[1] + (('/' + key[2]) if len(key) > 2 else '') + ('' if key[0] == home.get(key[1], key[0]) else ' c' + key[0])] = (P(mid[len(mid) // 2]), fb)
    for quad, ecol in edges:
        d.line(quad + [quad[0]], fill=ecol, width=1)
    if which == 'new':
        # R4 marking runs along the drawn boundaries (served samples); a run is drawn through the samples it covers
        drawn = set()
        for key, kinds, samples in items:
            wid = key[1]
            if wid in drawn or wid not in marks: continue
            drawn.add(wid)
            for (k, f, t, kind) in sorted(marks[wid]):
                st = MSTYLE.get(kind)
                if st is None: continue
                col, wpx, dash, gap = st
                seg = [(s_, pts[k]) for s_, pts in samples if f - 1e-6 <= s_ <= t + 1e-6 and k < len(pts)]
                for (sa, a), (sb, b) in zip(seg, seg[1:]):
                    if not (inside([a]) or inside([b])): continue
                    if dash > 0 and ((0.5 * (sa + sb)) % (dash + gap)) >= dash: continue
                    d.line([P(a), P(b)], fill=col + (255,), width=wpx)
        lx = 8
        for name, (col, wpx, dash, gap) in MSTYLE.items():
            d.rectangle([lx - 2, size - 22, lx + 8 * len(name) + 30, size - 4], fill=(0, 0, 0, 160))
            d.line([(lx, size - 13), (lx + 20, size - 13)], fill=col + (255,), width=wpx)
            d.text((lx + 24, size - 20), name, fill=(255, 255, 255, 255), font=small)
            lx += 8 * len(name) + 40
    img = Image.alpha_composite(base.convert('RGBA'), ov)
    if which == 'new':
        # gore area (design 2.3 / 2.6): yellow, hatched, solid outline
        mask = Image.new('L', img.size, 0); md = ImageDraw.Draw(mask)
        gl = []
        for comp, pts, gk in gores:
            if not inside(pts): continue
            # the polygon is the secondary edge then the primary edge reversed (point i faces point n-1-i); draw only the stretch
            # where the two edges are apart (where they coincide the outline would show as a line along the lane edge)
            n2 = len(pts) // 2
            apart = [i for i in range(n2) if math.dist(pts[i], pts[len(pts) - 1 - i]) > GORE_APART_M]
            if not apart: continue
            i0, i1 = apart[0], apart[-1]
            pts = pts[i0:i1 + 1] + pts[len(pts) - 1 - i1:len(pts) - i0]
            q = [P(p) for p in pts]
            gl.append(q)
            if gore_hatch.get(gk, not gore_hatch): md.polygon(q, fill=255)   # R4: only the gore areas the table hatches
        if gl:
            hatch = Image.new('RGBA', img.size, (255, 220, 0, 70)); hd = ImageDraw.Draw(hatch)
            for k in range(-size, 2 * size, 8): hd.line([(k, 0), (k + size, size)], fill=(230, 180, 0, 255), width=2)
            img = Image.composite(Image.alpha_composite(img, hatch), img, mask)
            od = ImageDraw.Draw(img)
            for q in gl: od.line(q + [q[0]], fill=(230, 180, 0, 255), width=2)
    img = img.convert('RGB')
    dd = ImageDraw.Draw(img)
    for txt, (p, fb) in labels.items():
        if 0 < p[0] < size and 0 < p[1] < size:
            dd.text((p[0] + 4, p[1] + 4), txt + ('' if fb == 'none' or which == 'old' else f' [{fb}]'), fill=(0, 0, 0), font=small)
    for n in notes:
        q = P((n['x'], n['y']))
        if 0 < q[0] < size and 0 < q[1] < size:
            dd.ellipse([q[0] - 4, q[1] - 4, q[0] + 4, q[1] + 4], outline=(0, 0, 0), width=2)
    dd.rectangle([0, 0, size, 24], fill=(255, 255, 255))
    cap = "  (gore outline drawn only where its edges are apart: drawing only)" if which == 'new' else ""
    dd.text((6, 3), f"{title}  {which.upper()}  E{E:.0f} N{N:.0f}  {2*half:.0f} m, north up{cap}", fill=(0, 0, 0), font=font)
    img.save(path, quality=90)
    return plain

if __name__ == '__main__':
    sites = json.loads(sys.argv[4])
    for s in sites:
        name, E, N = s['name'], s['E'], s['N']; half = s.get('half', 40); size = s.get('size', 800)
        plain = draw(E, N, half, size, 'new', s.get('title', name), f"{out}/{name}_new.jpg")
        draw(E, N, half, size, 'old', s.get('title', name), f"{out}/{name}_old.jpg")
        plain.save(f"{out}/{name}_dop.jpg", quality=90)
        print('ok', name)
