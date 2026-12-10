#!/usr/bin/env python3
"""
Blosm (Blender OSM) -> OBJ dışa aktarımında kaybolan malzeme renklerini geri yazar.

Blender'ın OBJ dışa aktarıcısı blosm'un node tabanlı renklerini .mtl'ye yazamaz,
tüm malzemeler Kd 0.8 0.8 0.8 olarak çıkar. Bu script malzeme adına göre renk atar:
  - adı 6 haneli hex olanlar (ör. "deeec3") doğrudan o renge çevrilir,
  - bilinen adlar (roads_*, wall, roof, vegetation...) aşağıdaki tablodan alınır,
  - bilinmeyenler gri kalır ve ekrana yazılır.
Ayrıca parlaklığı (Ks/Ns) düşürür ve ortam rengini (Ka) Kd'ye eşitler, yoksa
Gazebo'da her şey beyaza yakın ve plastik gibi görünür.

Kullanım:
    python3 fix_mtl.py campus.mtl            # yerinde düzeltir, campus.mtl.bak yedeği alır
    python3 fix_mtl.py campus.mtl -o yeni.mtl
"""
import argparse
import re
import shutil
import sys

COLORS = {
    # Yollar (asfalt tonları, büyük yol daha koyu)
    "roads_primary":      (0.22, 0.22, 0.23),
    "roads_secondary":    (0.25, 0.25, 0.26),
    "roads_tertiary":     (0.28, 0.28, 0.29),
    "roads_residential":  (0.31, 0.31, 0.32),
    "roads_unclassified": (0.31, 0.31, 0.32),
    "roads_service":      (0.34, 0.34, 0.35),
    "roads_pedestrian":   (0.62, 0.60, 0.56),
    "roads_track":        (0.50, 0.42, 0.30),
    # Yürüyüş yolları
    "paths_footway":      (0.78, 0.74, 0.66),
    "paths_cycleway":     (0.60, 0.36, 0.30),
    "paths_steps":        (0.60, 0.60, 0.60),
    # Alanlar
    "areas_pedestrian":   (0.74, 0.71, 0.66),
    "areas_railways":     (0.52, 0.48, 0.44),
    "railways":           (0.35, 0.30, 0.28),
    "vegetation":         (0.35, 0.55, 0.25),
    "forest":             (0.18, 0.38, 0.14),
    "water":              (0.20, 0.42, 0.70),
    # Binalar
    "wall":               (0.85, 0.82, 0.75),
    "roof":               (0.45, 0.45, 0.47),
    # Blosm'un isimle verdiği renkler
    "white":              (0.95, 0.95, 0.95),
    "black":              (0.06, 0.06, 0.06),
    "grey":               (0.50, 0.50, 0.50),
    "gray":               (0.50, 0.50, 0.50),
    "brown":              (0.45, 0.30, 0.18),
    "red":                (0.70, 0.15, 0.12),
    "orange":             (0.90, 0.50, 0.15),
    "yellow":             (0.92, 0.85, 0.30),
    "green":              (0.30, 0.55, 0.25),
    "blue":               (0.20, 0.35, 0.70),
}

HEX_RE = re.compile(r"^#?([0-9a-fA-F]{6})$")
DEFAULT = (0.6, 0.6, 0.6)

SPECULAR = (0.05, 0.05, 0.05)  # neredeyse mat
SHININESS = 10.0


def color_for(name):
    m = HEX_RE.match(name)
    if m:
        h = m.group(1)
        return tuple(int(h[i:i + 2], 16) / 255.0 for i in (0, 2, 4)), "hex"
    key = name.lower()
    if key in COLORS:
        return COLORS[key], "tablo"
    # "roads_xyz" gibi tabloda olmayan alt türler için ön eke bak
    for prefix, fallback in (("roads_", "roads_residential"),
                             ("paths_", "paths_footway"),
                             ("areas_", "areas_pedestrian")):
        if key.startswith(prefix):
            return COLORS[fallback], "ön ek"
    return DEFAULT, "bilinmiyor"


def fmt(rgb):
    return " ".join(f"{c:.6f}" for c in rgb)


def fix(lines):
    out = []
    current = None
    report = []
    for line in lines:
        s = line.strip()
        if s.startswith("newmtl "):
            current = s.split(None, 1)[1]
            rgb, src = color_for(current)
            report.append((current, rgb, src))
            out.append(line)
            continue
        if current is not None:
            key = s.split(None, 1)[0] if s else ""
            rgb = report[-1][1]
            if key == "Kd":
                out.append(f"Kd {fmt(rgb)}\n"); continue
            if key == "Ka":
                out.append(f"Ka {fmt(rgb)}\n"); continue
            if key == "Ks":
                out.append(f"Ks {fmt(SPECULAR)}\n"); continue
            if key == "Ns":
                out.append(f"Ns {SHININESS:.6f}\n"); continue
        out.append(line)
    return out, report


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mtl")
    ap.add_argument("-o", "--output", help="çıktı dosyası (verilmezse yerinde düzeltir)")
    args = ap.parse_args()

    with open(args.mtl, encoding="utf-8") as f:
        lines = f.readlines()

    new_lines, report = fix(lines)

    out_path = args.output or args.mtl
    if out_path == args.mtl:
        shutil.copyfile(args.mtl, args.mtl + ".bak")

    with open(out_path, "w", encoding="utf-8") as f:
        f.writelines(new_lines)

    for name, rgb, src in report:
        print(f"{name:22s} {fmt(rgb)}  ({src})")
    unknown = [n for n, _, s in report if s == "bilinmiyor"]
    print(f"\n{len(report)} malzeme düzeltildi -> {out_path}")
    if unknown:
        print("Tabloda olmayanlar (gri bırakıldı): " + ", ".join(unknown), file=sys.stderr)


if __name__ == "__main__":
    main()
