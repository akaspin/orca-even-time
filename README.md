# Even Time

An OrcaSlicer plugin against horizontal lines on walls that come from uneven layer times.

A layer that takes much longer or shorter than the one below cools differently and leaves a line around
the part: over a hole, at a solid layer, where one of the parts on the plate ends. Even Time measures the
time of every layer and prints a small tower beside the part that takes up the difference, so the layer
time changes gradually, as one soft wave without bends. It does not become equal everywhere: where the part itself gets quicker, as a
pyramid does, or a neighbour ends, or a single layer is slow (a bridge over a hole), the time comes down over a long stretch of
height. The moves of the part itself stay as they are.

![Layer times before and after](docs/img/et-graph.png)

A 44 mm frame with round and square holes and a pyramid beside it, 0.2 mm layers, Bambu ABS, Bambu Lab H2D: the time
of every layer as sliced and with Even Time. The peaks are the layers that close the holes.

## Install

From Orca Cloud: subscribe to [Even Time](https://cloud.orcaslicer.com/app/plugins/plugin-hub/318f068e-8fac-4b71-a41d-c995df9d6417),
sign in to OrcaSlicer with the same account, File -> Plugins -> activate Even Time, then step 3 below.

From a file:

1. Download `even_time.whl` from the
   [latest release](https://github.com/akaspin/orca-even-time/releases/latest).
2. In OrcaSlicer (2.5 or newer): **File -> Plugins -> Install local plugin**, pick `even_time.whl`.
3. Process settings, **Others** tab, **Slicing Pipeline Plugin -> Add plugin -> Even Time**, below all the others.

Building from the source: `python3 build.py` (the wheel goes to `dist/`).

While it works, a small panel under the 3D view shows the step and the progress; at the end it shows the result and
the print time before and after, and a notification repeats it. Cancelling the slice leaves the G-code as it was.

## Order of the plugins

**Even Time has to be the last one** in the Slicing Pipeline Plugin list (process, Others). The tower is
built for the layer times it sees, and a plugin after it would change them. With my other plugins:

1. [Curl Anchors](https://github.com/akaspin/orca-curl-anchors)
2. [Even Speed](https://github.com/akaspin/orca-even-speed)
3. Even Time

If another plugin runs after it, slicing stops with an error.

## The tower

- The print has a prime tower (several filaments): that one is used. Only its speed changes, and above the
  last filament change it is continued to the top.
- No prime tower: the plugin builds one, printed at the end of every layer but the last, with the shape, size and place of OrcaSlicer's Prime Tower settings
  (Multimaterial), even with the prime tower switched off. It has one wall and the sparse filling OrcaSlicer
  uses, and is no thing of beauty: it prints slower where a layer is short of time.
- Where the slowest tower is not enough, the printer waits above it.
- Filament change times are not counted.
- Several filaments: OrcaSlicer turns their order around on every layer, so a part of one color waits for its
  next layer once a long time and once only as long as its own share of the layer takes. Both are smoothed; for
  the short one the printer waits above the prime tower at the start of a layer.

## Where nothing is done

- Walls that would not show a line: a lattice whose outline jumps every few layers, a part whose layer time
  drifts slowly.
- Above the last wall that needs it there is no tower. If no wall needs it, there is no tower at all.

The curve starts anew where the whole outline of the plate breaks at one layer, for example at the edge
between a cube and a pyramid on it: the edge hides the line.

## Settings

Nothing needs to be set. To change it: File -> Plugins -> Even Time -> Config.

![Settings](docs/img/et-settings.png)

| Setting | Default | What it does |
|---|---|---|
| Steepest change | 3 %/mm | how much the layer time may change per millimetre of height; lower = softer and slower |
| Level around a slow layer | 0 mm | on an even wall the layers so far above and below a single slow layer take as long as it does; 0 = the gradient begins at once |
| Longest layer that counts | 60 s | longer layers count as this long and may stay visible |
| Slowest tower speed | 5 mm/s | short layers slow the tower down to this |
| Pause above the tower | on | where the slowest tower is not enough |
| Distance to the part | 6 mm | only if the prime tower's own place on the plate is taken |

## Limits

- It costs time and some filament: a 44 mm frame with a pyramid beside it went from 50 to 74 minutes.
- By object printing with more than one object, a prime tower with No sparse layers, and a plate without
  room for the tower stop the slicing with an error.
- The G-code flavor has to be Marlin (Bambu Lab printers are) with relative extrusion. A spiral vase is left alone.
- Parts with different layer heights on one plate take turns: the time between two layers of every part is smoothed on its own. That can double the print
  time of a small plate. OrcaSlicer's own prime tower does not allow different layer heights.
- OrcaSlicer shows the print time it estimated before the plugin; the time in the G-code is the right one.
- With three or more filaments in a layer only the one that goes on in the next layer is smoothed on its own.

## License

MIT, see [LICENSE](LICENSE).
