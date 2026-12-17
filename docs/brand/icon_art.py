# EastDynamics brand: original squared italic letterforms (stroke-built, bevel joins) and the app icon.
import sys
CHAR, BLACK, GREEN, DKGREEN, BONE = "#282932", "#0A0A0A", "#2E8C6A", "#1A5D4D", "#E0E0D4"
S = 20  # stroke
# centreline paths in a 100-high box; (width, path)
G = {
 "E": (70, "M70,10 H10 V90 H70 M10,50 H58"),
 "A": (70, "M10,100 V10 H60 V100 M10,54 H60"),
 "S": (70, "M70,10 H10 V50 H60 V90 H0"),
 "T": (72, "M0,10 H72 M36,10 V100"),
 "D": (70, "M10,10 H44 L60,26 V74 L44,90 H10 Z"),
 "Y": (70, "M10,0 V48 H60 V0 M35,48 V100"),
 "N": (72, "M10,100 V10 L62,90 V0"),
 "M": (86, "M10,100 V10 L43,54 L76,10 V100"),
 "I": (20, "M10,0 V100"),
 "C": (70, "M70,10 H10 V90 H70"),
}
def word(text, x0, y0, scale, color, gap=14, skew=-14):
    out, x = [], 0
    for ch in text:
        w, d = G[ch]
        out.append(f'<path transform="translate({x},0)" d="{d}"/>')
        x += w + gap
    total = (x - gap) * scale
    g = (f'<g transform="translate({x0},{y0}) skewX({skew}) scale({scale})" fill="none" stroke="{color}" stroke-width="{S}" '
         f'stroke-linejoin="miter" stroke-miterlimit="1.5" stroke-linecap="butt">' + "".join(out) + "</g>")
    return g, total
def width(text, scale, gap=14): return (sum(G[c][0] for c in text) + gap * (len(text) - 1)) * scale

def icon(size=256, small=False):
    r = 46
    s = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{size}" height="{size}" viewBox="0 0 256 256">',
         f'<defs><linearGradient id="bg" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="{CHAR}"/><stop offset="1" stop-color="{BLACK}"/></linearGradient></defs>',
         f'<rect x="6" y="6" width="244" height="244" rx="{r}" fill="url(#bg)"/>',
         f'<rect x="7.5" y="7.5" width="241" height="241" rx="{r-1}" fill="none" stroke="#3A3B47" stroke-width="3"/>']
    sw = 34 if not small else 40
    def g(col, dx, inner):
        return (f'<g transform="translate({60+dx},{44+dx}) skewX(-14)" fill="none" stroke="{col}" stroke-width="{sw}" '
                f'stroke-linejoin="miter" stroke-linecap="butt">{inner}</g>')
    e = '<path d="M150,17 H17 V151 H150"/>'
    tw = 15 if not small else 24
    tr = f'<path d="M20,100 H40 L94,42 L110,100 H150" stroke-linejoin="miter" stroke-miterlimit="10" stroke-linecap="butt" stroke-width="{tw}"/>'
    s.append(g(DKGREEN, 8, e))
    s.append(f'<g transform="translate(60,44) skewX(-14)" fill="none" stroke="{BONE}">{tr}</g>')
    s.append(g(GREEN, 0, e))
    s.append("</svg>")
    return "\n".join(s)

def lockup(h=120, dark=True, transparent=False):
    sc = 0.62; wE, wD = width("EAST", sc), width("DYNAMICS", sc)
    gap = 0.62 * 30
    W = int(h + 24 + wE + gap + wD + 30)
    bg = BLACK if dark else "#FFFFFF"
    east = BONE if dark else BLACK
    g1, _ = word("EAST", h + 24 + 12, (h - 100*sc) / 2, sc, east)
    g2, _ = word("DYNAMICS", h + 24 + 12 + wE + gap, (h - 100*sc) / 2, sc, GREEN)
    ic = icon(256).split("\n", 1)[1].rsplit("</svg>", 1)[0]
    rect = '' if transparent else f'<rect width="{W}" height="{h}" fill="{bg}"/>'
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{h}" viewBox="0 0 {W} {h}">' + rect +
            f'<g transform="scale({h/256})">{ic}</g>{g1}{g2}</svg>'), W

def wordmark(h=40, color_east=BONE):
    sc = h / 100; wE = width("EAST", sc); gap = sc * 30
    W = int(wE + gap + width("DYNAMICS", sc) + h * 0.3 + 4)
    g1, _ = word("EAST", h * 0.26, 0, sc, color_east)
    g2, _ = word("DYNAMICS", h * 0.26 + wE + gap, 0, sc, GREEN)
    return f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{h}" viewBox="0 0 {W} {h}">{g1}{g2}</svg>', W

def welcome():
    # NSIS welcome / finish panel, 164 x 314
    ic = icon(256).split("\n", 1)[1].rsplit("</svg>", 1)[0]
    sc = 0.205; g1, _ = word("EAST", 0, 0, sc, BONE); g2, _ = word("DYNAMICS", 0, 0, sc, GREEN)
    wE = width("EAST", sc); wD = width("DYNAMICS", sc)
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="164" height="314" viewBox="0 0 164 314">'
            f'<defs><linearGradient id="w" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="{CHAR}"/><stop offset="1" stop-color="{BLACK}"/></linearGradient></defs>'
            f'<rect width="164" height="314" fill="url(#w)"/>'
            f'<g transform="translate(27,46) scale({110/256})">{ic}</g>'
            f'<g transform="translate({(164 - wE) / 2 + 2},186)">{g1}</g><g transform="translate({(164 - wD) / 2 + 2},212)">{g2}</g>'
            f'<rect x="22" y="250" width="120" height="3" fill="{GREEN}"/><rect x="22" y="256" width="72" height="3" fill="{DKGREEN}"/></svg>')
def header():
    # NSIS inner-page header, 150 x 57, white page background: icon and the stacked wordmark
    ic = icon(256).split("\n", 1)[1].rsplit("</svg>", 1)[0]
    sc = 0.13; g1, _ = word("EAST", 0, 0, sc, BLACK); g2, _ = word("DYNAMICS", 0, 0, sc, DKGREEN)
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="150" height="57" viewBox="0 0 150 57"><rect width="150" height="57" fill="#FFFFFF"/>'
            f'<g transform="translate(3,7) scale({43/256})">{ic}</g>'
            f'<g transform="translate(56,12)">{g1}</g><g transform="translate(56,31)">{g2}</g></svg>')

out = sys.argv[1]
open(f"{out}/welcome.svg", "w").write(welcome())
open(f"{out}/header.svg", "w").write(header())
l, _ = lockup(160, transparent=True); open(f"{out}/lockup_transparent.svg", "w").write(l)
open(f"{out}/icon.svg", "w").write(icon(256))
open(f"{out}/icon_small.svg", "w").write(icon(256, small=True))
l, _ = lockup(); open(f"{out}/lockup_dark.svg", "w").write(l)
l, _ = lockup(dark=False); open(f"{out}/lockup_light.svg", "w").write(l)
w, _ = wordmark(40); open(f"{out}/wordmark.svg", "w").write(w)
w, _ = wordmark(40, BLACK); open(f"{out}/wordmark_light.svg", "w").write(w)
print("ok")
