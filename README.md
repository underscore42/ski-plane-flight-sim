# SKI PLANE (ski-plane-flight-sim)

A polygon flight sim proof of concept for the Neo Geo Pocket Color.
Studio So Not Kansai. All code, terrain and models are original.

Fly a red-and-white ski plane out of a valley aerodrome under Aoraki/Mount
Cook. The look and feel is borrowed from the real place, not the survey data.

1. Take off from the aerodrome.
2. Land uphill on the Tasman Glacier.
3. Take off downhill (the plane pivots itself round once you stop).
4. Round the summit of Aoraki.
5. Land back at the aerodrome.

The map view (Option, third press) shows the whole valley, north up, with
the aerodrome, the glacier zone and the summit marked, and your plane as
a red arrow.

Fuel burns with throttle. You can only refuel stopped at the aerodrome.
Run dry and you're gliding: flying is just falling and missing the ground.

![contact sheet](screenshots/contact.png)

## Controls

| Button | In the air | On the ground |
|---|---|---|
| A / B | Throttle up / down | Throttle up / down, B is brakes at idle |
| Left / Right | Roll (bank to turn) | Steer (needs power or speed) |
| Down / Up | Pull up / push down | Down lifts off once fast enough |
| Option | Chase, cockpit, map | Chase, cockpit, map |
| B + Option | Draw mode: FILL, WIRE, EDGE, XFRM | Draw mode |

A landing needs a gentle descent (under about 900 ft/min), wings level, a
touchdown under 80 kt, and either a strip or flat ground. Anything else crashes.

## Draw modes (wireframe)

Hold **B** and press **Option** in flight to cycle the draw mode. It shows on
the bottom HUD line in place of TIME.

| Mode | What's drawn |
|---|---|
| FILL | Normal |
| WIRE | Polygon outlines only |
| EDGE | Edges worked out, no pixels written |
| XFRM | The 3D maths only: transform, project, clip, cull. No polygons drawn |

Comparing the frame rate across the modes shows where the time goes: on the
same engine in KNS : GPR, the PC sim puts it at about 53% transform and
projection, 32% edge walking and 15% writing pixels.

![wireframe](screenshots/ski-wireframe.jpg)

*Screenshot from the real ROM in an emulator.*

## How it works

`src/engine.c` is a flat-shaded polygon engine (to be shared with the
Tamaki Drive racer):
- **Viewport:** 160×80, drawn as a packed-2bpp framebuffer in 200 tiles.
  Two banks, swapped by rewriting the map in V-blank. The HUD sits in map
  rows 10-18.
- **Pipeline:** a Q14 3×3 camera matrix, clipping at the near plane,
  perspective from a reciprocal table (no division per vertex), an edge
  walk, then span fills straight into tile RAM.
- **Horizon:** filled from the camera matrix, so it rolls with the plane.
- **Sprite target:** the player's plane is drawn into a 6×4 block of
  sprite tiles (double-buffered). It gets its own palette (true red and
  white) and a see-through colour 0, while the terrain keeps sky, tussock,
  snow and rock.
- **Terrain:** a 16 km × 16 km heightmap of 512 m cells, each two
  flat-shaded triangles with the sun baked in (`tools/mkfly.py`). The flat
  valley floor is the horizon fill, so it costs nothing. Cells draw
  farthest first from a ring table, and a coarse 1 km grid carries the
  ranges out to about 5 km.

The PC harness (`tools/sim`) runs the real C, renders from the remapped
registers, and estimates TLCS-900H clocks per operation. It predicts about
**10 fps**. That's an estimate: hardware or Mednafen has the last word, and
the HUD shows the real FPS.

## Build

```
python3 tools/mkfly.py      # regenerate src/fly_data.c/h (already included)
make                        # bin/skiplane.ngp (needs toolchain.mk from your devkit)
tools/sim/build.sh          # PC harness: SHOTS="x,y,z,hd,pitch,roll,view;..." or PLAN="frames:buttons;..."
```

Checked: gcc `-fsyntax-only` against the real headers, gcc `-std=c89
-pedantic -Wdeclaration-after-statement`, no ternaries, no signed `/` or `%`.
Not yet built with cc900.

## Things to try on hardware

- The real FPS (HUD bottom right). If it's under 8, drop `RF` (fine radius)
  from 4 to 3 in `main.c`.
- Whether scroll-plane colour 0 is see-through. Either way works: plane 2
  sits behind with the same sky colours.
- Sprite palette 0 and tiles 464-511 for the plane block.
