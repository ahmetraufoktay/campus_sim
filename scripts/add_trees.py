#!/usr/bin/env python3
"""
OSM haritasından Gazebo dünyasına ağaç ekler.

Kaynaklar (OSM etiketleri):
  1. natural=tree         -> haritadaki gerçek tekil ağaçlar, birebir konumunda
  2. natural=tree_row     -> ağaç sıraları, çizgi boyunca eşit aralıkla
  3. natural=wood, landuse=forest            -> sık (koru)
     leisure=park, leisure=garden            -> orta sıklık
     landuse=grass, landuse=meadow, scrub    -> seyrek
Alanlara dağıtılan ağaçlar binaların, yolların, sahaların ve suyun
üstüne/yakınına konmaz. Zemin yüksekliği OBJ içindeki "Terrain" mesh'inden okunur.

Koordinatlar: blosm ile aynı transverse Mercator projeksiyonu, orijin = OSM
<bounds> merkezi (veya --lat/--lon). Kampüs modelinin SDF'teki <pose>'u
(ör. z=-50) ağaçlara da otomatik uygulanır.

Çıktılar:
  - campus.sdf içinde <!-- TREES BEGIN --> ... <!-- TREES END --> bloğu
    (yeniden çalıştırınca eski blok silinip yenisi yazılır; .bak yedeği alınır)
  - trees.csv: id, kaynak, x, y, z, yaw, lat, lon (rapor/README için)

Örnek:
  python3 add_trees.py --osm map.osm --obj worlds/campus/campus.obj \
      --sdf worlds/campus/campus.sdf --seed 42 --max 400
"""
import argparse
import csv
import math
import random
import re
import shutil
import sys
import xml.etree.ElementTree as ET
from collections import defaultdict

R_EARTH = 6378137.0

# Alan türü -> (aralık [m], tutma olasılığı)
AREA_DENSITY = {
    ("natural", "wood"):    (7.0, 0.9),
    ("landuse", "forest"):  (7.0, 0.9),
    ("leisure", "park"):    (12.0, 0.7),
    ("leisure", "garden"):  (12.0, 0.6),
    ("natural", "scrub"):   (14.0, 0.5),
    ("landuse", "grass"):   (18.0, 0.45),
    ("landuse", "meadow"):  (20.0, 0.35),
}

# Ağaç konmayacak alanlar
EXCLUDE_AREAS = {
    ("leisure", "pitch"), ("leisure", "track"), ("leisure", "swimming_pool"),
    ("leisure", "playground"), ("natural", "water"), ("landuse", "construction"),
    ("amenity", "parking"), ("landuse", "railway"),
}

# Yol yarı genişliği [m] (ağaç gövdesinin yola uzaklığı buna + clearance)
ROAD_HALF_WIDTH = {
    "motorway": 9, "trunk": 8, "primary": 7, "primary_link": 5,
    "secondary": 6, "secondary_link": 4.5, "tertiary": 5, "tertiary_link": 4,
    "residential": 4, "unclassified": 4, "living_street": 3.5, "service": 3,
    "pedestrian": 3, "track": 2.5, "footway": 1.5, "path": 1.2,
    "cycleway": 1.5, "steps": 1.5, "bridleway": 1.5, "rest_area": 4,
}


# ------------------------------------------------------------------ projeksiyon
class TransverseMercator:
    """blosm'un kullandığı küresel transverse Mercator (k=1)."""

    def __init__(self, lat0, lon0):
        self.lat0 = math.radians(lat0)
        self.lon0 = math.radians(lon0)

    def fromGeographic(self, lat, lon):
        lat = math.radians(lat)
        dlon = math.radians(lon) - self.lon0
        B = math.sin(dlon) * math.cos(lat)
        x = 0.5 * R_EARTH * math.log((1 + B) / (1 - B))
        y = R_EARTH * (math.atan(math.tan(lat) / math.cos(dlon)) - self.lat0)
        return x, y

    def toGeographic(self, x, y):
        x /= R_EARTH
        y /= R_EARTH
        D = y + self.lat0
        lon = math.atan(math.sinh(x) / math.cos(D))
        lat = math.asin(math.sin(D) / math.cosh(x))
        return math.degrees(lat), math.degrees(lon + self.lon0)


# ------------------------------------------------------------------ geometri
def point_in_poly(x, y, poly):
    inside = False
    n = len(poly)
    j = n - 1
    for i in range(n):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if (yi > y) != (yj > y):
            xc = (xj - xi) * (y - yi) / (yj - yi) + xi
            if x < xc:
                inside = not inside
        j = i
    return inside


def seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    if L2 == 0:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def bbox(pts):
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    return min(xs), min(ys), max(xs), max(ys)


class Grid:
    """Basit uzamsal indeks: nesneleri kapladıkları hücrelere koyar."""

    def __init__(self, cell):
        self.cell = cell
        self.cells = defaultdict(list)

    def _range(self, x0, y0, x1, y1):
        c = self.cell
        for i in range(int(math.floor(x0 / c)), int(math.floor(x1 / c)) + 1):
            for j in range(int(math.floor(y0 / c)), int(math.floor(y1 / c)) + 1):
                yield i, j

    def add(self, item, bb):
        for k in self._range(*bb):
            self.cells[k].append(item)

    def query(self, x, y, r=0.0):
        seen = set()
        for k in self._range(x - r, y - r, x + r, y + r):
            for it in self.cells.get(k, ()):
                if id(it) not in seen:
                    seen.add(id(it))
                    yield it


# ------------------------------------------------------------------ OSM
def load_osm(path):
    root = ET.parse(path).getroot()
    b = root.find("bounds")
    bounds = None
    if b is not None:
        bounds = tuple(float(b.get(k)) for k in ("minlat", "minlon", "maxlat", "maxlon"))
    nodes, node_tags, ways, rels = {}, {}, {}, []
    for el in root:
        tags = {t.get("k"): t.get("v") for t in el.findall("tag")}
        if el.tag == "node":
            nodes[el.get("id")] = (float(el.get("lat")), float(el.get("lon")))
            if tags:
                node_tags[el.get("id")] = tags
        elif el.tag == "way":
            ways[el.get("id")] = ([nd.get("ref") for nd in el.findall("nd")], tags)
        elif el.tag == "relation":
            members = [(m.get("type"), m.get("ref"), m.get("role")) for m in el.findall("member")]
            rels.append((members, tags))
    return bounds, nodes, node_tags, ways, rels


def join_rings(segments):
    """Açık way parçalarını uç uca ekleyip kapalı halkalar üretir."""
    segs = [list(s) for s in segments if len(s) >= 2]
    rings = []
    while segs:
        ring = segs.pop(0)
        changed = True
        while ring[0] != ring[-1] and changed:
            changed = False
            for i, s in enumerate(segs):
                if s[0] == ring[-1]:
                    ring += s[1:]
                elif s[-1] == ring[-1]:
                    ring += s[::-1][1:]
                elif s[-1] == ring[0]:
                    ring = s[:-1] + ring
                elif s[0] == ring[0]:
                    ring = s[::-1][:-1] + ring
                else:
                    continue
                segs.pop(i)
                changed = True
                break
        if ring[0] == ring[-1] and len(ring) >= 4:
            rings.append(ring)
    return rings


def polygons_from_osm(nodes, ways, rels, proj):
    """(tags, outer_polys, inner_polys) listesi döndürür, metre cinsinden."""

    def to_xy(ids):
        return [proj.fromGeographic(*nodes[i]) for i in ids if i in nodes]

    out = []
    for wid, (ids, tags) in ways.items():
        if tags and len(ids) >= 4 and ids[0] == ids[-1]:
            poly = to_xy(ids)
            if len(poly) >= 4:
                out.append((tags, [poly], []))
    for members, tags in rels:
        if tags.get("type") != "multipolygon":
            continue
        outer = [ways[r][0] for t, r, role in members if t == "way" and r in ways and role != "inner"]
        inner = [ways[r][0] for t, r, role in members if t == "way" and r in ways and role == "inner"]
        o = [to_xy(r) for r in join_rings(outer)]
        i = [to_xy(r) for r in join_rings(inner)]
        o = [p for p in o if len(p) >= 4]
        if o:
            out.append((tags, o, i))
    return out


# ------------------------------------------------------------------ arazi
class Terrain:
    def __init__(self, obj_path, object_name="Terrain"):
        verts = []
        tris = []
        cur = None
        with open(obj_path, encoding="utf-8", errors="replace") as f:
            for line in f:
                if line.startswith("v "):
                    p = line.split()
                    verts.append((float(p[1]), float(p[2]), float(p[3])))
                elif line.startswith("o ") or line.startswith("g "):
                    cur = line[2:].strip()
                elif line.startswith("f ") and cur == object_name:
                    idx = []
                    for tok in line.split()[1:]:
                        k = int(tok.split("/")[0])
                        idx.append(k - 1 if k > 0 else len(verts) + k)
                    for a in range(1, len(idx) - 1):
                        tris.append((idx[0], idx[a], idx[a + 1]))
        if not tris:
            sys.exit(f"HATA: OBJ içinde '{object_name}' adlı arazi nesnesi bulunamadı "
                     f"(--terrain-name ile adını ver ya da --flat-z kullan).")
        self.tris = [(verts[a], verts[b], verts[c]) for a, b, c in tris]
        self.grid = Grid(10.0)
        for t in self.tris:
            self.grid.add(t, bbox(t))
        print(f"Arazi: {len(self.tris)} üçgen", file=sys.stderr)

    def height(self, x, y):
        for (a, b, c) in self.grid.query(x, y):
            d = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
            if abs(d) < 1e-12:
                continue
            l1 = ((b[1] - c[1]) * (x - c[0]) + (c[0] - b[0]) * (y - c[1])) / d
            l2 = ((c[1] - a[1]) * (x - c[0]) + (a[0] - c[0]) * (y - c[1])) / d
            l3 = 1 - l1 - l2
            if l1 >= -1e-9 and l2 >= -1e-9 and l3 >= -1e-9:
                return l1 * a[2] + l2 * b[2] + l3 * c[2]
        return None


# ------------------------------------------------------------------ SDF
def campus_pose(sdf_text, model_name):
    m = re.search(r'<model\s+name="%s"[^>]*>.*?<pose>([^<]+)</pose>' % re.escape(model_name),
                  sdf_text, re.S)
    if not m:
        return (0, 0, 0, 0, 0, 0)
    v = [float(x) for x in m.group(1).split()]
    return tuple(v + [0] * (6 - len(v)))


def write_sdf(sdf_path, block):
    with open(sdf_path, encoding="utf-8") as f:
        text = f.read()
    text = re.sub(r"\n?[ \t]*<!-- TREES BEGIN -->.*?<!-- TREES END -->[ \t]*\n?", "\n",
                  text, flags=re.S)
    if "</world>" not in text:
        sys.exit("HATA: SDF içinde </world> bulunamadı.")
    shutil.copyfile(sdf_path, sdf_path + ".bak")
    text = re.sub(r"([ \t]*)</world>", lambda m: block + m.group(1) + "</world>", text, count=1)
    with open(sdf_path, "w", encoding="utf-8") as f:
        f.write(text)


# ------------------------------------------------------------------ ana akış
def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--osm", required=True)
    ap.add_argument("--obj", help="arazi yüksekliği için campus.obj")
    ap.add_argument("--sdf", required=True, help="ağaçların ekleneceği world dosyası")
    ap.add_argument("--campus-model", default="davutpasa_campus",
                    help="SDF'teki kampüs modelinin adı (pose'u ağaçlara uygulanır)")
    ap.add_argument("--terrain-name", default="Terrain")
    ap.add_argument("--flat-z", type=float, help="arazi yerine sabit zemin yüksekliği (mesh koordinatında)")
    ap.add_argument("--lat", type=float, help="orijin enlemi (varsayılan: bounds merkezi)")
    ap.add_argument("--lon", type=float, help="orijin boylamı (varsayılan: bounds merkezi)")
    ap.add_argument("--model", default="model://oak_tree")
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--max", type=int, default=400, help="en fazla ağaç sayısı")
    ap.add_argument("--density", type=float, default=1.0,
                    help="alan ağaçları için sıklık çarpanı (0.5 = yarı yarıya seyrek)")
    ap.add_argument("--clearance", type=float, default=2.5,
                    help="ağaç gövdesinin bina/yol kenarına en az uzaklığı [m]")
    ap.add_argument("--min-spacing", type=float, default=5.0, help="iki ağaç arası en az mesafe [m]")
    ap.add_argument("--row-spacing", type=float, default=8.0, help="tree_row boyunca aralık [m]")
    ap.add_argument("--no-osm-trees", action="store_true", help="natural=tree / tree_row kullanma")
    ap.add_argument("--no-areas", action="store_true", help="alanlara dağıtım yapma")
    ap.add_argument("--csv", default="trees.csv")
    ap.add_argument("--dry-run", action="store_true", help="SDF'e yazma, sadece CSV ve özet")
    args = ap.parse_args()

    rng = random.Random(args.seed)

    bounds, nodes, node_tags, ways, rels = load_osm(args.osm)
    if args.lat is not None and args.lon is not None:
        lat0, lon0 = args.lat, args.lon
    elif bounds:
        lat0, lon0 = (bounds[0] + bounds[2]) / 2, (bounds[1] + bounds[3]) / 2
    else:
        sys.exit("HATA: OSM'de <bounds> yok, --lat ve --lon ver.")
    proj = TransverseMercator(lat0, lon0)

    # Kırpma kutusu: OSM bounds
    if bounds:
        bx0, by0 = proj.fromGeographic(bounds[0], bounds[1])
        bx1, by1 = proj.fromGeographic(bounds[2], bounds[3])
        clip = (min(bx0, bx1), min(by0, by1), max(bx0, bx1), max(by0, by1))
    else:
        clip = (-1e9, -1e9, 1e9, 1e9)

    def in_clip(x, y, m=2.0):
        return clip[0] + m <= x <= clip[2] - m and clip[1] + m <= y <= clip[3] - m

    terrain = None if args.flat_z is not None else (Terrain(args.obj, args.terrain_name) if args.obj else None)
    if terrain is None and args.flat_z is None:
        sys.exit("HATA: --obj (arazi) ya da --flat-z vermelisin.")

    def ground(x, y):
        return args.flat_z if terrain is None else terrain.height(x, y)

    # --- engeller: binalar, dışlanan alanlar, yollar
    polys = polygons_from_osm(nodes, ways, rels, proj)
    blocked = Grid(25.0)      # (outer, inners, buffer)
    for tags, outer, inner in polys:
        is_bld = "building" in tags or "building:part" in tags
        is_excl = any((k, tags.get(k)) in EXCLUDE_AREAS for k in tags)
        if is_bld or is_excl:
            for o in outer:
                blocked.add((o, inner, args.clearance if is_bld else 1.0), bbox(o))

    roads = Grid(25.0)
    for ids, tags in ways.values():
        hw = tags.get("highway")
        if hw is None and "railway" in tags:
            hw = "_rail"
        if hw is None:
            continue
        hwid = ROAD_HALF_WIDTH.get(hw, 4.0 if hw == "_rail" else 2.0)
        pts = [proj.fromGeographic(*nodes[i]) for i in ids if i in nodes]
        for a, b in zip(pts, pts[1:]):
            roads.add((a, b, hwid), bbox([a, b]))

    def is_free(x, y):
        for outer, inner, buf in blocked.query(x, y, args.clearance):
            if point_in_poly(x, y, outer) and not any(point_in_poly(x, y, h) for h in inner):
                return False
            for a, b in zip(outer, outer[1:]):
                if seg_dist(x, y, a[0], a[1], b[0], b[1]) < buf:
                    return False
        for a, b, hw in roads.query(x, y, 10.0):
            if seg_dist(x, y, a[0], a[1], b[0], b[1]) < hw + args.clearance:
                return False
        return True

    trees = []              # (kaynak, x, y)
    placed = Grid(args.min_spacing)

    def too_close(x, y, d):
        for (_, tx, ty) in placed.query(x, y, d):
            if math.hypot(tx - x, ty - y) < d:
                return True
        return False

    def try_add(src, x, y, spacing, check_free=True):
        if not in_clip(x, y):
            return False
        if check_free and not is_free(x, y):
            return False
        if too_close(x, y, spacing):
            return False
        if ground(x, y) is None:
            return False
        t = (src, x, y)
        trees.append(t)
        placed.add(t, (x, y, x, y))
        return True

    stats = defaultdict(int)

    # 1) Tekil ağaçlar: gerçek konum, sadece bina içinde değilse
    if not args.no_osm_trees:
        for nid, tags in node_tags.items():
            if tags.get("natural") == "tree":
                x, y = proj.fromGeographic(*nodes[nid])
                inside_bld = any(point_in_poly(x, y, o) for o, _, buf in blocked.query(x, y) if buf > 1.0)
                if not inside_bld and try_add("osm_tree", x, y, 2.0, check_free=False):
                    stats["osm_tree"] += 1

        # 2) Ağaç sıraları
        for ids, tags in ways.values():
            if tags.get("natural") != "tree_row":
                continue
            pts = [proj.fromGeographic(*nodes[i]) for i in ids if i in nodes]
            carry = 0.0
            for a, b in zip(pts, pts[1:]):
                L = math.hypot(b[0] - a[0], b[1] - a[1])
                d = carry
                while d <= L:
                    t = d / L if L else 0
                    x, y = a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])
                    if try_add("tree_row", x, y, args.row_spacing * 0.6, check_free=False):
                        stats["tree_row"] += 1
                    d += args.row_spacing
                carry = d - L

    # 3) Alanlar (yoğun olandan seyreğe)
    if not args.no_areas:
        area_list = []
        for tags, outer, inner in polys:
            for key in AREA_DENSITY:
                if tags.get(key[0]) == key[1]:
                    area_list.append((AREA_DENSITY[key], key, outer, inner))
                    break
        area_list.sort(key=lambda a: a[0][0])
        for (spacing, prob), key, outer, inner in area_list:
            spacing /= max(args.density, 1e-3) ** 0.5
            for o in outer:
                x0, y0, x1, y1 = bbox(o)
                gx = x0
                while gx < x1:
                    gy = y0
                    while gy < y1:
                        x = gx + rng.uniform(0, spacing)
                        y = gy + rng.uniform(0, spacing)
                        keep = rng.random() < prob
                        if keep and point_in_poly(x, y, o) and \
                                not any(point_in_poly(x, y, h) for h in inner):
                            if try_add(f"{key[0]}={key[1]}", x, y,
                                       max(args.min_spacing, spacing * 0.6)):
                                stats[f"{key[0]}={key[1]}"] += 1
                        gy += spacing
                    gx += spacing

    # Sınır: OSM ağaçları önce kalsın, alanlardan rastgele seç
    if len(trees) > args.max:
        fixed = [t for t in trees if t[0] in ("osm_tree", "tree_row")]
        rest = [t for t in trees if t[0] not in ("osm_tree", "tree_row")]
        rng.shuffle(rest)
        trees = (fixed + rest)[:args.max]
        print(f"Uyarı: {args.max} ağaçla sınırlandı (--max).", file=sys.stderr)

    # --- SDF pozu: kampüs modelinin pozu ağaçlara da uygulanır
    with open(args.sdf, encoding="utf-8") as f:
        sdf_text = f.read()
    px, py, pz, _, _, pyaw = campus_pose(sdf_text, args.campus_model)
    cy, sy = math.cos(pyaw), math.sin(pyaw)

    rows = []
    lines = ["    <!-- TREES BEGIN -->",
             f"    <!-- add_trees.py | seed={args.seed} | origin lat={lat0:.7f} lon={lon0:.7f} "
             f"| campus pose=({px:g},{py:g},{pz:g},yaw={pyaw:g}) | n={len(trees)} -->"]
    for n, (src, x, y) in enumerate(trees, 1):
        z = ground(x, y)
        wx = px + cy * x - sy * y
        wy = py + sy * x + cy * y
        wz = pz + z
        yaw = rng.uniform(-math.pi, math.pi)
        name = f"tree_{n:04d}"
        lat, lon = proj.toGeographic(x, y)
        rows.append([name, src, f"{wx:.3f}", f"{wy:.3f}", f"{wz:.3f}", f"{yaw:.4f}",
                     f"{lat:.7f}", f"{lon:.7f}"])
        lines += [
            "    <include>",
            f"      <uri>{args.model}</uri>",
            f"      <name>{name}</name>",
            f"      <pose>{wx:.3f} {wy:.3f} {wz:.3f} 0 0 {yaw:.4f}</pose>",
            "      <static>true</static>",
            "    </include>",
        ]
    lines.append("    <!-- TREES END -->")
    block = "\n".join(lines) + "\n"

    with open(args.csv, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["name", "source", "x", "y", "z", "yaw", "lat", "lon"])
        w.writerows(rows)

    if not args.dry_run:
        write_sdf(args.sdf, block)

    final = defaultdict(int)
    for src, _, _ in trees:
        final[src] += 1
    print(f"Orijin: lat={lat0:.7f} lon={lon0:.7f}  seed={args.seed}")
    print(f"  {'kaynak':20s} {'eklenen':>8s} {'aday':>8s}")
    for k, v in sorted(stats.items(), key=lambda kv: -kv[1]):
        print(f"  {k:20s} {final.get(k, 0):8d} {v:8d}")
    print(f"Toplam {len(trees)} ağaç -> "
          f"{'(dry-run) ' if args.dry_run else args.sdf + ', '}{args.csv}")


if __name__ == "__main__":
    main()
