# EastDynamics brand artwork. Wordmark: Saira SemiExpanded Bold Italic (SIL Open Font License) converted to outlines,
# "EAST" in bone and "DYNAMICS" in race green; icon: the italic E whose middle arm is a speed trace (old_brand.icon).
import sys, importlib.util
sys.path.insert(0, ".")
from textpath import text_path, cap_height
spec = importlib.util.spec_from_file_location("old", "icon_art.py"); old = importlib.util.module_from_spec(spec)
sys.argv_saved = sys.argv; sys.argv = ["x", "/tmp"]; spec.loader.exec_module(old); sys.argv = sys.argv_saved
CHAR, BLACK, GREEN, DKGREEN, BONE = old.CHAR, old.BLACK, old.GREEN, old.DKGREEN, old.BONE
FONT, VAR = "Saira-Italic.ttf", {"wdth": 112.5, "wght": 700}
TRK = 0.01  # tracking (em)

def words(cap, x, base, c1, c2, gap=0.0):
    """EAST + DYNAMICS outlines with the given cap height (px), baseline at base. Returns svg, width."""
    size = cap / cap_height(FONT, 1, VAR)
    d1, w1 = text_path(FONT, "EAST", size, x, base, TRK, VAR)
    d2, w2 = text_path(FONT, "DYNAMICS", size, x + w1 + gap * size + TRK * size, base, TRK, VAR)
    return f'<path d="{d1}" fill="{c1}"/><path d="{d2}" fill="{c2}"/>', w1 + gap * size + TRK * size + w2

def icon_inner():
    return old.icon(256).split("\n", 1)[1].rsplit("</svg>", 1)[0]

def wordmark(h=40, east=BONE):
    cap = h * 0.8; g, w = words(cap, h * 0.06, h * 0.9, east, GREEN)
    W = int(w + h * 0.2)
    return f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{h}" viewBox="0 0 {W} {h}">{g}</svg>'

def lockup(h=160, dark=True, transparent=False):
    cap = h * 0.34; g, w = words(cap, h + h * 0.16, h / 2 + cap / 2, BONE if dark else BLACK, GREEN)
    W = int(h + h * 0.16 + w + h * 0.18)
    rect = "" if transparent else f'<rect width="{W}" height="{h}" fill="{BLACK if dark else "#FFFFFF"}"/>'
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{h}" viewBox="0 0 {W} {h}">{rect}'
            f'<g transform="scale({h / 256})">{icon_inner()}</g>{g}</svg>')

def welcome():
    # NSIS welcome / finish panel 164 x 314: icon, stacked wordmark, two green rules
    cap = 15
    size = cap / cap_height(FONT, 1, VAR)
    d1, w1 = text_path(FONT, "EAST", size, 0, 0, TRK, VAR); d2, w2 = text_path(FONT, "DYNAMICS", size, 0, 0, TRK, VAR)
    e, _ = text_path(FONT, "EAST", size, (164 - w1) / 2, 196, TRK, VAR); dy, _ = text_path(FONT, "DYNAMICS", size, (164 - w2) / 2, 220, TRK, VAR)
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="164" height="314" viewBox="0 0 164 314">'
            f'<defs><linearGradient id="w" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="{CHAR}"/><stop offset="1" stop-color="{BLACK}"/></linearGradient></defs>'
            f'<rect width="164" height="314" fill="url(#w)"/><g transform="translate(27,46) scale({110/256})">{icon_inner()}</g>'
            f'<path d="{e}" fill="{BONE}"/><path d="{dy}" fill="{GREEN}"/>'
            f'<rect x="22" y="250" width="120" height="3" fill="{GREEN}"/><rect x="22" y="256" width="72" height="3" fill="{DKGREEN}"/></svg>')

def header():
    # NSIS inner-page header 150 x 57 on white: icon and the stacked wordmark
    cap = 10.4
    size = cap / cap_height(FONT, 1, VAR)
    e, _ = text_path(FONT, "EAST", size, 53, 25, TRK, VAR); dy, _ = text_path(FONT, "DYNAMICS", size, 53, 42, TRK, VAR)
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="150" height="57" viewBox="0 0 150 57"><rect width="150" height="57" fill="#FFFFFF"/>'
            f'<g transform="translate(3,7) scale({43/256})">{icon_inner()}</g><path d="{e}" fill="{BLACK}"/><path d="{dy}" fill="{DKGREEN}"/></svg>')

out = sys.argv[1]
open(f"{out}/icon.svg", "w").write(old.icon(256)); open(f"{out}/icon_small.svg", "w").write(old.icon(256, small=True))
open(f"{out}/wordmark.svg", "w").write(wordmark(40)); open(f"{out}/wordmark_light.svg", "w").write(wordmark(40, BLACK))
open(f"{out}/lockup_dark.svg", "w").write(lockup(160)); open(f"{out}/lockup_light.svg", "w").write(lockup(160, dark=False))
open(f"{out}/lockup_transparent.svg", "w").write(lockup(160, transparent=True))
open(f"{out}/welcome.svg", "w").write(welcome()); open(f"{out}/header.svg", "w").write(header())
print("ok")
