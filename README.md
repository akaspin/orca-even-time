# Even Time

An OrcaSlicer plugin against horizontal lines on walls that come from uneven layer times.

A layer that takes much longer or shorter than the one below cools differently and leaves a line around
the part: over a hole, at a solid layer, where one of the parts on the plate ends. Even Time measures the
time of every layer and prints a small tower beside the part that takes up the difference, so the layer
time changes gradually. It does not become equal everywhere: around a slow layer (a solid one, a bridge over
a hole), or where a part ends or gets quicker, the time rises and falls over a long stretch of height. The
moves of the part itself stay as they are, unless you let the walls nobody sees
[give the time first](#marking-places-with-a-filament).

**Bambu Lab printers only** for now: the plugin reads the G-code OrcaSlicer writes for them. For other printers
slicing stops with an error; remove Even Time from the process there.

![Layer times before and after](docs/img/et-graph.png)

A 44 mm frame with round and square holes and a pyramid beside it, 0.2 mm layers, Bambu ABS, Bambu Lab H2D: the time
of every layer without and with Even Time, Even Speed on in both. The peaks are the floor of the square holes (4 mm), the
layer that closes the holes (14.2 mm) and the top of the frame (19 mm).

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

- The print has a prime tower (several filaments): that one is used. Its outer wall prints slower where a layer is
  short of time, the purging stays as it is, and above the last filament change the tower goes on up.
- No prime tower: the plugin builds one, printed at the end of a layer. It
  stands beside the parts, and on a full plate in the nearest free spot between them; the zones the printer keeps for
  itself stay free. Its shape and width come from OrcaSlicer's Prime Tower settings (Multimaterial), even with the prime tower switched off. It has one wall and the sparse filling OrcaSlicer uses, only the first layer is solid. It is
  no thing of beauty: it prints slower where a layer is short of time.
- The tower ends with the last wall that needs it.
- Where the slowest tower is not enough, the printer waits above it.
- Filament change times are not counted.
- Several filaments: OrcaSlicer turns their order around on every layer, so a part of one color waits for its
  next layer once a long time and once only as long as its own share of the layer takes. Both are smoothed; for
  the short one the printer waits above the prime tower at the start of a layer.

## Where nothing is done

- A lattice whose outline jumps every few layers would not show a line.
- A part whose layer time only drifts slowly has none.
- The first layer and the layers of "Number of slow layers" are slow for the sake of the bed: the times above are not
  fitted to them.
- A spiral vase is one line without an end, there is no place for a tower layer in it.

If no wall needs it, there is no tower at all.

The curve starts anew where the outline of everything on the plate breaks at one layer, for example at the edge
between a cube and a pyramid on it: the edge hides the line.

## Settings

Nothing needs to be set. To change it: File -> Plugins -> Even Time -> Config.

![Settings](docs/img/et-settings.png)

The names in the settings window open the same pictures.

| Setting | Default | What it is |
|---|---|---|
| [Smoothing](#smoothing) | Normal | how much print time an even wall is worth |
| [Steepest change](#steepest-change) | 3 %/mm | how fast the layer time may change with height |
| [Level around a slow layer](#level-around-a-slow-layer) | 0 mm | how long the time stays level around a slow layer |
| [Full effect up to](#full-effect-up-to) | 60 s | how much long layers count |
| [Slowest tower speed](#slowest-tower-speed) | 5 mm/s | how slow the tower may print |
| [Pause above the tower](#pause-above-the-tower) | on | a wait where the slowest tower is not enough |
| [Slow potentially inside details first](#slow-potentially-inside-details-first) | off | walls inside recesses take the time before the tower does |
| [Distance to the part](#distance-to-the-part) | 6 mm | how far beside the parts the tower stands |

The graphs show the time of every layer but the first of a small ABS part on a Bambu Lab H2D; the minutes are the whole print.

### Smoothing

A slider from Light to Full that sets the two numbers below it, Steepest change and Full effect up to. The part is a 120 x 90 mm slab: its solid layers take minutes, the sparse ones 20 seconds.

![Smoothing](docs/img/settings/smoothing.png)

What the slider does to a disc of 7.7 hours, with layers of 6 to 9 minutes and one of 16 minutes on top of its floor:

| Smoothing | Steepest change | Full effect up to | Print time | Biggest step between two layers |
|---|---|---|---|---|
| no plugin | | | 7 h 41 min | 576 s, more than double |
| Normal | 3 %/mm | 60 s | 9 h 43 min | 9.6 % |
| Strong | 3 %/mm | 120 s | 10 h 42 min | 4.8 % |
| Very strong | 3 %/mm | 300 s | 12 h 51 min | 1.9 % |
| Full | 3 %/mm | 600 s | 14 h 19 min | 0.9 % |

Light (6 %/mm, 30 s) sees nothing to do on that disc. Where every layer takes less than a minute, Normal is Full already.

### Steepest change

How much the layer time may change per millimetre of height. Lower = a longer, softer gradient and more time added; too high = soft bands on the wall.

![Steepest change](docs/img/settings/steepest-change.png)

### Level around a slow layer

On an even wall the layers so far above and below a single slow layer (a bridge, a solid layer) take as long as it does, the gradient begins after them; 0 = it begins at once. The part has a slit half way up; Steepest change is 10 here,
so that it shows.

![Level around a slow layer](docs/img/settings/level-around-a-slow-layer.png)

### Full effect up to

The longer a layer takes beyond this, the less a step in its time shows, and the bigger a step is left. Lower = less time added on slow prints.

![Full effect up to](docs/img/settings/full-effect-up-to.png)

### Slowest tower speed

Where a layer is short of time the tower prints slower, but no slower than this; the rest of the time the printer waits above it. OrcaSlicer's Actual Speed view:

![Slowest tower speed](docs/img/settings/slowest-tower-speed.png)

### Pause above the tower

Where the slowest tower is not enough, the printer waits above it and prints the tower after that. Off = such layers stay shorter, and the line stays on the wall.

![Pause above the tower](docs/img/settings/pause-above-the-tower.png)

### Slow potentially inside details first

With this box ticked the walls and floors inside pockets, holes and boxes give the time first: where a layer is short, they slow
down, to 10 mm/s at the least, and the tower takes only what is left. The inner walls that back the outside are not touched. The
insides may get visible bands instead, and the plugin cannot tell the bottom of a pocket from the bottom of a vase, so the box is off by
default. The disc below, Smoothing at Normal: 9 h 31 min instead of 9 h 43 min, no tower and no waiting (it had waits of up to 8 minutes).

**It takes holes too, also those that something has to fit into.** On the disc below it lets go of every bayonet and bolt hole.
If the part has such holes, leave the box off and mark the pockets one by one. In the picture (Actual Speed) the pockets
print slowly, the tower faster, the outside as before.

![Slow potentially inside details first](docs/img/settings/slow-potentially-inside-details-first.png)

### Distance to the part

How far beside the parts the plugin's own tower stands. OrcaSlicer's prime tower (several filaments) you move yourself.

![Distance to the part](docs/img/settings/distance-to-the-part.png)

## What to even, and what not

Even walls cost time, so decide by what each surface is for:

| Surface | Even it |
|---|---|
| The outside that is looked at, walls and tops | yes |
| Where parts fit together: holes for bolts, bayonets, pins and bearings, threads, slides, faces that bear on something | yes: the fit depends on it |
| Recesses around those holes, pockets that save plastic, ducts: walls and floors | no: mark them, [below](#marking-places-with-a-filament) |

Example, a disc with 14 bayonet holes, 4 bolt holes and 20 pockets between its ribs: the rim and the 18 holes stay even, the
pockets are marked.

## Marking places with a filament

Where nobody looks and nothing fits (the inside of a pocket, a duct, the back of a part) you can tell the plugins so, place by
place. OrcaSlicer 2.5 has no plugin settings for a place on the part, so a copy of the filament stands in for them. It
works the same in Even Time and [Even Speed](https://github.com/akaspin/orca-even-speed).

1. **Copy the filament.** Take the filament the part prints with, save it as a user preset under another name (for
   example `ABS - unseen`) and write in its **Notes** tab, a line for each plugin to switch off:

       even_speed: off
       even_time: off

2. **Add it to the project** as one more filament. Give it a colour you see well on the part, and on a printer with two
   nozzles the same nozzle as the filament of the part.
3. **Mark the places** with it, either way:
   - **a modifier**: right click the part, Add Modifier, a box or any other shape around the place, and choose the marking filament for it
     in the object list. Best for pockets and whole regions, easy to move, and the part keeps its XY size compensation;
   - **colour painting** (the brush in the toolbar) for faces a box does not fit. OrcaSlicer switches the XY hole and contour
     compensation off for a painted part.
4. **Slice.** The plugin has to be in the Slicing Pipeline Plugin list. The preview shows one filament and no filament changes.

The marking filament never prints: right after the part is cut into layers the plugin puts the marked places back into
it, and OrcaSlicer builds the walls as if nothing had been marked. No filament change, no purging, no seam inside the
wall. It must not be the filament of a whole part.

| Note | What the plugin does in the marked places |
|---|---|
| `even_speed: off` | Even Speed does not slow them down and does not measure them: they print at the speed they were sliced with, or at the new one if that is faster |
| `even_time: off` | Even Time slows them first, down to 10 mm/s, where a layer is short of time; the tower takes only what is left. Often none is needed |

**A mark goes straight through the walls.** A spot on the outer wall takes the inner walls behind it too, square to the wall,
down to the innermost one, however thin the modifier or the paint is. It ends where the spot ends: a line that runs on past it is cut
there, and the rest is evened as before. An inner wall that also backs a visible outer wall (a thin rib marked on one side) is
evened: its bumps show through. Spots and gaps shorter than 1 mm along the line are passed over.

**Without the plugin such a project prints with real filament changes and a purge tower.** If you remove the plugins
from the process, take the marks off too. The preview tells: with the plugins working the second filament uses 0 g.

## Limits

- It costs time and some filament: a 44 mm frame with a pyramid beside it went from 50 to 75 minutes.
- Ironing makes single layers very slow, and their neighbours are slowed down with them: a small plate of 67 minutes took 210.
  Light takes about a quarter off that; without ironing the same plate takes 96.
- On a big part one slow layer costs a lot: a disc with layers of 6 to 9 minutes and a 16 minute layer on top of its floor went from
  7.7 to 9.7 hours, with waits of up to 8 minutes. Move Smoothing towards Light, or remove the plugin where a line does not matter.
- By object printing with more than one object, a prime tower with No sparse layers, and a plate without
  room for the tower stop the slicing with an error; it says how big a free spot the tower needs.
- Bambu Lab printers only, with relative extrusion.
- Parts with different layer heights on one plate take turns, so the time between two layers of every part is smoothed
  on its own, times above a minute not counted, whatever Smoothing says. That can double the print time of a small plate. Label objects has to be on, or no tower is built.
  With its own prime tower on, OrcaSlicer does not slice parts with different layer heights.
- OrcaSlicer shows the print time it estimated before the plugin; the time in the G-code is the right one.
- With three or more filaments in a layer only the one that goes on in the next layer is smoothed on its own.

## License

MIT, see [LICENSE](LICENSE).
