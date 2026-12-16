import sys, glob
from PIL import Image
fs = sorted(glob.glob(sys.argv[1] + "/*.ppm"))
cols = int(sys.argv[3]) if len(sys.argv) > 3 else 3
ims = [Image.open(f).resize((320, 304), Image.NEAREST) for f in fs]
W = Image.new("RGB", (320 * cols + 4 * (cols - 1), 308 * ((len(ims) + cols - 1) // cols)), (0, 0, 0))
for i, im in enumerate(ims): W.paste(im, ((i % cols) * 324, (i // cols) * 308))
W.save(sys.argv[2])
