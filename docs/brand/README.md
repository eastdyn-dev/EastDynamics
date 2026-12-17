# EastDynamics brand

- **Wordmark:** Saira SemiExpanded Bold Italic (Saira by Omnibus-Type, SIL Open Font License 1.1, via Google Fonts),
  converted to outlines so the artwork does not need the font. "EAST" in bone, "DYNAMICS" in race green
  (black and deep green on white).
- **Icon:** an italic E on a charcoal-to-black tile; its middle arm is a speed trace rising into a braking point.
- **Colours:** black `#0A0A0A`, charcoal `#282932`, race green `#2E8C6A`, deep green `#1A5D4D`, bone `#E0E0D4`.

`python3 make_brand.py <out dir>` regenerates every SVG (needs fontTools and `Saira-Italic[wdth,wght].ttf` from
google/fonts, saved as `Saira-Italic.ttf` next to the script). The app uses `resources/app.ico`,
`resources/logo_wordmark.png` and `resources/logo_lockup.png`; the installer uses `installer/welcome.bmp` and
`installer/header.bmp`.
