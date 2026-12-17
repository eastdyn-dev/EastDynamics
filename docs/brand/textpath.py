# Text -> SVG outlines (font-independent logo artwork) with fontTools; variable fonts are instanced first.
from fontTools.ttLib import TTFont
from fontTools.pens.svgPathPen import SVGPathPen
from fontTools.pens.transformPen import TransformPen
_cache = {}
def load(path, variations=None):
    key = (path, tuple(sorted((variations or {}).items())))
    if key not in _cache:
        f = TTFont(path)
        if variations and "fvar" in f:
            from fontTools.varLib.instancer import instantiateVariableFont
            f = instantiateVariableFont(f, variations)
        _cache[key] = f
    return _cache[key]
def text_path(path, text, size, x=0, y=0, tracking=0.0, variations=None, skew=0.0):
    """Outline of text with the baseline at y, starting at x; size = font size in px; tracking in em; skew = shear factor (x += skew * height)."""
    f = load(path, variations); gs = f.getGlyphSet(); cmap = f.getBestCmap(); upm = f["head"].unitsPerEm
    s = size / upm; pen = SVGPathPen(gs); cx = 0.0
    hmtx = f["hmtx"]
    kern = None
    for ch in text:
        g = cmap[ord(ch)]
        tp = TransformPen(pen, (s, 0, -skew * s, -s, x + cx, y))  # y flipped; shear x by -skew*y_font
        gs[g].draw(tp)
        cx += hmtx[g][0] * s + tracking * size
    return pen.getCommands(), cx - tracking * size
def cap_height(path, size, variations=None):
    f = load(path, variations); os2 = f["OS/2"]; upm = f["head"].unitsPerEm
    ch = getattr(os2, "sCapHeight", 0) or int(0.7 * upm)
    return ch * size / upm
