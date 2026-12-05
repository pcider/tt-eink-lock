#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT_DIR"

IVERILOG="${IVERILOG:-/opt/homebrew/bin/iverilog}"
VVP="${VVP:-/opt/homebrew/bin/vvp}"
if ! command -v "$IVERILOG" >/dev/null 2>&1; then
    IVERILOG="iverilog"
    VVP="vvp"
fi

OUT_DIR="test/out"
mkdir -p "$OUT_DIR"
rm -f "$OUT_DIR"/frame_*.pbm "$OUT_DIR"/frame_*.png "$OUT_DIR"/frames.txt "$OUT_DIR"/tb_eink.vvp

echo "[1/3] Compiling RTL + SSD1681 testbench..."
"$IVERILOG" -g2012 -Wall -o "$OUT_DIR/tb_eink.vvp" \
    src/ascii_7seg.v \
    src/project.v \
    test/tb_eink.v

echo "[2/3] Running simulation..."
SIM_LOG="$OUT_DIR/sim.log"
"$VVP" "$OUT_DIR/tb_eink.vvp" | tee "$SIM_LOG"

if ! grep -q "RESULT: PASS" "$SIM_LOG"; then
    echo "FAIL: Verilog simulation did not pass."
    exit 1
fi

echo "[3/3] Verifying rendered frames, writing frames.txt and PNGs..."
python3 - <<'PYEOF'
import os, struct, zlib, sys

# Load glyph table from .ref/ascii_glyphs.csv if available, else built-in copy
glyphs = {}
csv_path = ".ref/ascii_glyphs.csv"
if os.path.exists(csv_path):
    with open(csv_path) as f:
        next(f)
        for line in f:
            parts = line.strip().split(",")
            glyphs[int(parts[0], 16)] = int(parts[-1], 2)
else:
    # Minimal fallback for the tested characters
    fallback = {
        ord(' '): 0b00000000, ord('0'): 0b00111111, ord('1'): 0b00000110,
        ord('2'): 0b01011011, ord('3'): 0b01001111, ord('4'): 0b01100110,
        ord('5'): 0b01101101, ord('6'): 0b01111101, ord('7'): 0b00000111,
        ord('8'): 0b01111111, ord('9'): 0b01101111, ord('E'): 0b01111001,
        ord('G'): 0b00111101, ord('S'): 0b01101101, ord('d'): 0b01011110,
        ord('o'): 0b01011100, ord('n'): 0b01010100,
    }
    glyphs = fallback

expected_frames = [
    ("    ", False, "Post-reset blank frame with 2px border"),
    ("   E", False, "TEXT mode: entered 'E'"),
    ("  EG", False, "TEXT mode: entered 'G'"),
    (" EGG", False, "TEXT mode: entered 'G'"),
    ("EGGS", False, "TEXT mode: entered 'S'"),
    ("0100", True,  "TIMER mode: 01:00 (start)"),
    ("0050", True,  "TIMER mode: 00:50"),
    ("0040", True,  "TIMER mode: 00:40"),
    ("0030", True,  "TIMER mode: 00:30"),
    ("0020", True,  "TIMER mode: 00:20"),
    ("0010", True,  "TIMER mode: 00:10"),
    ("donE", False, "TIMER mode: 00:00 -> donE (alarm active)"),
]

def render_golden(chars, colon):
    """Return 200x200 list of strings of '0' (white) / '1' (black) matching PBM P1."""
    gs = [glyphs.get(ord(c), 0x80) for c in chars]
    rows = []
    for y in range(200):
        row = []
        in_y = 52 <= y <= 147
        ly = y - 52
        for x in range(200):
            black = (x <= 1 or x >= 198 or y <= 1 or y >= 198)
            if colon and (97 <= x <= 102) and ((72 <= y <= 79) or (116 <= y <= 123)):
                black = True
            if in_y and x >= 8:
                slot = (x - 8) // 48
                lx = (x - 8) % 48
                g = gs[slot]
                if ((g & 0x01) and 4 <= lx <= 35 and 0 <= ly <= 7) or \
                   ((g & 0x02) and 32 <= lx <= 39 and 4 <= ly <= 47) or \
                   ((g & 0x04) and 32 <= lx <= 39 and 48 <= ly <= 91) or \
                   ((g & 0x08) and 4 <= lx <= 35 and 88 <= ly <= 95) or \
                   ((g & 0x10) and 0 <= lx <= 7 and 48 <= ly <= 91) or \
                   ((g & 0x20) and 0 <= lx <= 7 and 4 <= ly <= 47) or \
                   ((g & 0x40) and 4 <= lx <= 35 and 44 <= ly <= 51) or \
                   ((g & 0x80) and 41 <= lx <= 46 and 90 <= ly <= 95):
                    black = True
            row.append('1' if black else '0')
        rows.append(''.join(row))
    return rows

def read_pbm(path):
    with open(path) as f:
        tokens = f.read().split()
    assert tokens[0] == "P1", f"Bad magic in {path}"
    w, h = int(tokens[1]), int(tokens[2])
    assert (w, h) == (200, 200), f"Bad dims {w}x{h} in {path}"
    bits = "".join(tokens[3:])
    assert len(bits) == 40000, f"Bad pixel count {len(bits)} in {path}"
    return [bits[r*200:(r+1)*200] for r in range(200)]

def write_png_from_rows(rows, png_path):
    """Write 200x200 8-bit grayscale PNG using only Python stdlib (zlib + struct)."""
    w, h = 200, 200
    raw = bytearray()
    for row in rows:
        raw.append(0)  # filter type 0 (None)
        raw.extend(0 if ch == '1' else 255 for ch in row)

    def chunk(ctype, data):
        c = ctype + data
        return struct.pack(">I", len(data)) + c + struct.pack(">I", zlib.crc32(c) & 0xFFFFFFFF)

    ihdr = struct.pack(">IIBBBBB", w, h, 8, 0, 0, 0, 0)
    png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", zlib.compress(bytes(raw), 9)) + chunk(b"IEND", b"")
    with open(png_path, "wb") as f:
        f.write(png)

errors = 0
lines = []
for idx, (chars, colon, desc) in enumerate(expected_frames):
    pbm_path = f"test/out/frame_{idx}.pbm"
    png_path = f"test/out/frame_{idx}.png"
    if not os.path.exists(pbm_path):
        print(f"FAIL: missing {pbm_path}")
        errors += 1
        continue
    actual = read_pbm(pbm_path)
    golden = render_golden(chars, colon)
    mismatches = sum(a != g for ra, rg in zip(actual, golden) for a, g in zip(ra, rg))
    black_px = sum(ch == '1' for r in actual for ch in r)
    write_png_from_rows(actual, png_path)
    status = "OK" if mismatches == 0 else f"MISMATCH({mismatches} px)"
    if mismatches != 0:
        errors += 1
    shown = f"{chars[:2]}:{chars[2:]}" if colon else chars
    summary = f"frame_{idx:02d}: [{shown}]  black_px={black_px:5d}  check={status}  -- {desc}"
    print(" ", summary)
    lines.append(summary)

# Check no unexpected extra frames exist
extra = [f for f in os.listdir("test/out") if f.startswith("frame_") and f.endswith(".pbm")
         and int(f[len("frame_"):-len(".pbm")]) >= len(expected_frames)]
if extra:
    print(f"FAIL: unexpected extra frames: {extra}")
    errors += 1

with open("test/out/frames.txt", "w") as f:
    f.write("\n".join(lines) + "\n")

if errors:
    print(f"FAIL: {errors} frame verification error(s).")
    sys.exit(1)

print(f"PASS: All {len(expected_frames)} frames verified pixel-exact and converted to PNG.")
PYEOF
