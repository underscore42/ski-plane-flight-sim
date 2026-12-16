#!/bin/sh
# PC harness: tools/sim/build.sh [scenario.c]  -> $SIMDIR/sim (default /tmp/fly-sim)
set -e
H=$(cd "$(dirname "$0")" && pwd); SRC="$H/../../src"; W="${SIMDIR:-/tmp/fly-sim}"
mkdir -p "$W/out" "$W/shim"; cp "$H"/shim/*.h "$W/shim/"; cp "$H"/*.c "$W/" ; cp "$H"/*.inc "$W/" 2>/dev/null || true
for f in main.c engine.c; do
  sed -E 's/\(((volatile )?(u8|u16|u32)) ?\*\)(0x[0-9A-Fa-f]+)/(\1 *)(R+\4)/g' "$SRC/$f" > "$W/$f"
done
cat "$H/dbg.inc" >> "$W/main.c"
cp "$SRC"/fly_data.c "$SRC"/fly_data.h "$SRC"/engine.h "$SRC"/eng_tab.h "$SRC"/sound.c "$SRC"/sound.h "$SRC"/carthdr.h "$W/"
cd "$W" && gcc -O1 -g -Wall -Wno-main -Wno-unused-function -Wno-unused-variable -Ishim -I. -o sim sim.c main.c engine.c fly_data.c sound.c "${1:-scen.c}" 2>&1 | grep -v "^$" | head -40
echo "built $W/sim"
