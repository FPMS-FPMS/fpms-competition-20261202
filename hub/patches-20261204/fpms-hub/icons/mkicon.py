from PIL import Image, ImageDraw, ImageFont
import os
def icon(S):
    k = 4; W = S * k                                  # draw 4x, downsample = smooth edges
    im = Image.new("RGB", (W, W)); d = ImageDraw.Draw(im)
    top, bot = (0x4a, 0x8c, 0x5f), (0x1f, 0x3a, 0x29)   # forest green -> deep
    for y in range(W):
        t = y / (W - 1); d.line([(0, y), (W, y)], fill=tuple(int(a + (b - a) * t) for a, b in zip(top, bot)))
    leaf, bark, drop = (0xe6, 0xf4, 0xcf), (0xa6, 0x69, 0x2f), (0x8f, 0xcf, 0x5f)
    cx = W * 0.5; tx = W * 0.44
    # pine: three stacked tiers + trunk, upper 60 % of the icon
    tiers = [(0.13, 0.30, 0.17), (0.24, 0.43, 0.24), (0.36, 0.57, 0.31)]   # (top y, base y, half width)
    for ty, by, hw in tiers:
        d.polygon([(tx, W * ty), (tx - W * hw, W * by), (tx + W * hw, W * by)], fill=leaf)
    d.rectangle([tx - W * 0.045, W * 0.57, tx + W * 0.045, W * 0.645], fill=bark)
    # water drop beside the tree (the rovers water and spray)
    dx, dy, r = W * 0.83, W * 0.45, W * 0.06
    d.ellipse([dx - r, dy - r, dx + r, dy + r], fill=drop)
    d.polygon([(dx - r * 0.93, dy - r * 0.35), (dx, dy - r * 2.3), (dx + r * 0.93, dy - r * 0.35)], fill=drop)
    # wordmark
    f = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", int(W * 0.19))
    tw = d.textlength("FPMS", font=f)
    d.text((cx - tw / 2, W * 0.66), "FPMS", font=f, fill=(0xff, 0xff, 0xff))
    return im.resize((S, S), Image.LANCZOS)
out = os.path.expanduser("~/fpms-hub/icons")
for s in (180, 512):
    icon(s).save(f"{out}/icon-{s}.png", optimize=True)
print("ok")
