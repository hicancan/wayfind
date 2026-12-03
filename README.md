# wayfind

A place-independent Rust kernel for walking and cycling on connected outdoor
and indoor networks. Route between level-qualified positions or multi-entry
targets, then feed location and floor fixes into a navigation session. The
routing, floor logic and Simplified Chinese guidance live in `core`; WebAssembly,
TypeScript, Kotlin and C# use the same JSON protocol.

```text
core/     graph validation, spatial index, A*, alternatives, guidance, navigation
wasm/     wasm-bindgen Router and Navigator
native/   UniFFI 0.32 Router and Navigator for Android (Kotlin) and Windows (C#)
js/       typed ESM package and real WebAssembly tests
python/   authoring-time outdoor topology and indoor graph builder
```

Only `wayfind-graph/2` JSON is accepted. Unknown top-level fields are ignored.
Nodes are `[longitude, latitude, level, height_m, building?]`. Coordinates
are WGS84. Levels are signed integers: 0 means outdoors, 1 and above are
building floors, negative levels are basements. `height_m` is the local
walking-surface elevation in metres, measured from one datum chosen by the
caller. A supplied building is a stable identifier, never an outdoor field.
An edge is `[a, b, metres, flags, name_index, kind]`; direction is inferred
when the undirected edge is traversed. A name index of `-1` means unnamed.
Shapes contain only intermediate WGS84 positions in a → b order. A pair of
distinct nodes may share coordinates, including two landings above one another.

```json
{
  "format": "wayfind-graph/2",
  "nodes": [[0, 0, 0, 0], [0.0001, 0, 0, 0], [0.0001, 0, 1, 0, "hall"],
            [0.0002, 0, 1, 0, "hall"], [0.0002, 0, 2, 3, "hall"],
            [0.0003, 0, 2, 3, "hall"], [0.0003, 0, 2, 3, "hall"]],
  "edges": [[0, 1, 11, 3, 0, "path"], [1, 2, 0, 1, -1, "door"], [2, 3, 11, 1, -1, "path"],
            [3, 4, 3, 1, -1, "lift"], [4, 5, 11, 1, -1, "path"], [5, 6, 0, 1, -1, "door"]],
  "shapes": [[], [], [], [], [], []],
  "names": ["甲路"],
  "flags": {"walk": 1, "bike": 2, "steps": 4, "connector": 8, "public": 16},
  "targets": {"gate": [0], "阅览室": [6]},
  "room_targets": ["阅览室"]
}
```

An optional top-level labels object maps stable target IDs to human-facing
display names. For example, an ID of "hall/room-301" can have the label
"三楼阅览室". Empty, missing, and unknown-ID labels do not alter routing.
The unmodified ID remains in target_id; an authored name is returned separately
as target_label. Directions and spoken prompts use the authored display name
when present, including departure and arrival. Old v2 graphs do not need edits.

A room target lists all usable door nodes in `targets`; the route chooses
the best across all of them. The optional `room_targets` array marks target
IDs for room-specific arrival text. Optional `landmarks` entries have a
non-blank `name` and valid WGS84 `at` position. Neither data nor geographic
assumptions are bundled. Use the [graph builder](python/) to author v2.

`path` and inner `door` edges never change floors. At-grade exterior
doors may cross between 0 and a building level within a 0.30 m elevation
difference; this marks entry or exit, not vertical travel. Only `stairs`
and `lift` carry vertical travel. Snap candidates have both ends on the
requested level. Off-network connectors stay on that level and contribute
geometry, distance and time.

Time uses 1.25 m/s walking, 4.2 m/s cycling, and 1.25 m/s on connectors
in both modes. Doors add 1 second to walking traversal. Stairs use 0.55 m/s
up, 0.75 m/s down, and 0.6 m/s without measured rise. Lift edges cost a
25-second wait plus travel at 1.2 m/s using at least the absolute rise.
A lift edge represents one ride, so publish direct edges between served
stops without taking more than one boarding wait per ride. Bike mode
excludes stairs, lifts, and indoor edges; avoid_steps also excludes stairs
for walking. An outdoor bike request to an indoor room returns one route
with one outdoor mode change. It first prefers a reachable bike-permitted,
non-public path endpoint at a usable building entrance. Otherwise it chooses
a reachable exterior path up to 20 m of authored walking links from a relevant
entrance and times both legs at their own speeds. It never asserts a marked
bike rack from graph proximity. If no suitable transfer and walking route
exist, it returns no route. An indoor departure requested as bike is a walk
route, without assuming the traveller acquires a bike along the way.

Mixed routes retain the requested starting mode and expose mode_change with
geometry_index, offset_m, from, to, optional building and the walked distance
to the used entrance, walk_to_entrance_m. They include a mode_change maneuver
and mark the mode on each segment; navigation adds active_mode. Its instructions
and floor checks follow the active leg. These fields are omitted from ordinary
routes. Use a 0.4.1+ Navigator for a mixed route: the new maneuver isn't
understood by 0.4.0 even though both versions read wayfind-graph/2 input.

```ts
import { initialize, Router, Navigator } from 'wayfind';
await initialize(); // Node: pass WASM bytes read with fs.readFile instead
const router = new Router(graphJson);
const { routes } = router.route({
  origin: { position: [0.00005, 0], level: 0 },
  destination: { type: 'target', id: '阅览室' },
  mode: 'walk', avoid_steps: false, max_snap_distance_m: 100, alternatives: 3,
});
const navigator = new Navigator(routes[0]);
const update = navigator.update(0.00005, 0, 0, 5, null, 0);
console.log(update.next, update.voice_prompts, update.off_route, update.arrived);
navigator.free();
router.free();
```

`alternatives` is the total requested count (1–3, default 1). Following the
local-optimality, stretch and sharing criteria of [Abraham et al., *Alternative
routes in road networks*](https://doi.org/10.1145/2444016.2444019), penalty-search
candidates must pass all of these checks in `core`:

- At most 40% slower than the best route, using original travel times.
- At most 75% shared network length relative to the shorter path, against every
  earlier accepted route.
- Sampled local optimality: network windows costing up to T = 25% of the best
  route's travel time must cost at most 1.10 times their own shortest-path cost.
  Samples include all traversal boundaries and edge interiors at intervals no
  greater than T/8. Every sampled endpoint pair within T is tested with bounded
  Dijkstra, respecting mode and stair restrictions and using unpenalized costs.
  Off-network endpoint connectors contribute to the best time but are not
  themselves searchable network windows.
- No repeated graph node, bearing reversal greater than 150° between arms
  separated by up to 30 m of travel (including shapes and short cross-links), or
  return within 15 m of an earlier point after more than 60 m of travel.
  Geometry checks compare like levels and buildings, so a legitimate turn
  back on another floor is not rejected. They compare continuous segments
  with a 0.1 mm conservative numerical allowance.

The best route remains the unpenalized shortest path. Sixteen penalty searches
are attempted; this is not exhaustive enumeration. If fewer candidates pass,
fewer routes are returned. Local optimality is sampled, not a proof over every
continuous subpath; the geometric checks also reject detours where missing
graph links leave no shorter network path.

Route metrics use declared lengths; `geometry_offsets_m` maps vertices to those
lengths. `geometry` is the XY projection of `path`, whose corresponding
vertices are `{position, level, heightM, building?}`. Coincident landings on
different floors are retained in both arrays. Route segments expose `kind`,
`from_level` and `to_level`. Maneuvers include bearings, offsets, distance
to the next maneuver and Chinese instructions for doors, floor changes, how
to leave stairs or a lift, and which room has been reached. Turn bands are 15°/45°/135°, sampled over up to 10 m within each
adjoining segment. Departure names its target and initial compass direction;
arrival names its target and the entrance side, inferred from the final
connector's bearing (or ahead when no side can be inferred). Turn/continue
instructions include distance to the next decision; the final one says how far
to arrival. Spoken distances round to 10 m below 100 m, otherwise 50 m, and
never say zero metres. Exact distances remain in the numeric fields.

`route.via` describes the route consistently across clients. Accumulated lengths
include unnamed network segments. If a named way dominates, its name is used;
otherwise the landmark covering the greatest nearby unnamed route length is
used, weighted by proximity within 80 m and sampled every 10 m. Endpoint targets
are excluded. Ties are deterministic; without a nearby landmark it says 沿途道路.
Callers may name paths from sourced area outlines rather than nearby road names.

Turns choose the nearest landmark within 35 m. Equal distances prefer the
longer name, then lexical order, since the format carries no size or prominence
metadata. `maneuver.landmark` exposes its name, coordinates and relation:
`ahead`, `passed`, or `north`/`east`/`south`/`west`. Ahead/passed use the incoming
bearing; cardinal relations describe the path's side of the landmark (e.g.
`east` renders “在甲广场东侧”). Depart/arrive never choose a landmark.
`target_id` identifies a depart/arrive target, otherwise null.

Opposite turns on joins of at most 8 m cancel into continuing along the route
or a slight turn. Unnamed joins of up to 25 m between nearly parallel arms
receive the same treatment. Entrance spurs and short joins do not trigger
minor turns below 60°; genuine junctions retain their turns and forks.
Ordinary outdoor maneuvers are spaced by 10 m. Indoor smoothing only folds a
short, near-aligned pair on one uninterrupted same-floor corridor, with
junction, door and accessibility boundaries preserved. At most one close
decision is appended to an ordinary indoor instruction; unmerged decisions
remain available. Consecutive same-direction stairs in one building can be
announced as a single run to the final level without removing any landing,
segment, or physical route cost. Arrival and typed actions can be closer. Close ordinary decisions that cannot cancel are retained in
`following_actions` and spoken together. Outdoor turns can reference landmarks;
a turn folded into departure excludes the origin from its landmark choices.
`leads_to_arrival` marks the last instruction before arrival.

Navigation timestamps are monotonic, nonnegative safe-integer milliseconds;
heading may be null and every fix must supply a signed integer level.
Sessions match only that floor (or the appropriate transfer landing), constrain
subsequent matching to a forward window and keep progress monotonic. They announce at 100 m
(bike: 200 m), 30 m and near the maneuver, once per stage; missed stages are
coalesced. Off-route means over `max(20, 2 × accuracy)` metres away for three
consecutive fixes or eight seconds. Outdoor arrival latches within 15 m of the true destination. Indoors it
requires the destination floor, a distance within 4 m and no more than
12 m left along the route. ETA uses remaining planned segment times.
The caller supplies floor fixes and reroutes if needed.
Voice prompts use the same landmark and target semantics, e.g.
“100 米后在甲广场东侧右转”, “前方右转”, and “已到达end附近，入口在您的左侧”. Ordinary voice prompts require at least 10 m of progress;
floor and door actions can be closer.

On Windows use PowerShell 7, Rust stable with `wasm32-unknown-unknown`,
`aarch64-linux-android` and `x86_64-linux-android`, wasm-pack, wasm-bindgen
0.2.122, cargo-ndk, Node, Android NDK and JDK. Run `pwsh ./build.ps1` to verify
everything, or individually:

```powershell
cargo test --workspace
cargo test --release
npm ci --prefix js
npm run build --prefix js
npm test --prefix js
pwsh native/build.ps1
```

Set `WAYFIND_GRAPH_FILE` to a local graph for the optional integration test;
unset or absent files skip it. It checks all target pairs in the main walking
component and times 1,000 reproducible random routes, including geometry and
maneuvers, with an 800 ms release ceiling. External data is never committed.
The same configuration enables a 300-pair reproducible alternatives audit,
requesting three routes per pair. Every returned alternative is checked for
U-turns/returns and local optimality; an unrestricted A* independently verifies
the sampled window costs. With `-- --nocapture`, the audit prints the number of
returned alternatives, requests returning one/two/three routes, and unique
rejected candidates per request by first failing rule (stretch, sharing,
repeated node, reversal, near-return, local optimality). Repeated penalty
attempts at the same candidate count once.
For optional guidance regression checks, also set `WAYFIND_SAMPLE_ORIGIN` to a
target id and `WAYFIND_SAMPLE_DESTINATIONS` to a JSON array of destination ids.
Outdoor walking routes must have at most 10 maneuvers. Ordinary maneuvers
are spaced by at least 10 m and turn instructions include distance. Unset configuration
or an absent graph skips this check. For human review of any three routes:

```powershell
cargo run --locked --release -p wayfind-core --example guidance -- $env:WAYFIND_GRAPH_FILE start end-a end-b end-c
```

The example prints readable instruction lists and route offsets. Add `--json`
before the graph path for full response JSON with unrounded metrics.

Android outputs are `native/build/jniLibs/{arm64-v8a,x86_64}`, the Windows library `native/build/windows/wayfind_native.dll`, and
`native/build/kotlin`, package `top.hicancan.wayfind`. Override `-NdkPath`,
`-JdkPath` or `-OutputDirectory` as needed. Add the native libraries and generated
Kotlin to an app with JNA's Android AAR. Kotlin and C# receive the same native metadata: `Router(graphJson)` accepts
only v2 and routes return response JSON. `Navigator(routeJson)` updates with
`(lon, lat, level, accuracyM, headingDeg, timestampMs)`, in that order.
The level type is a signed 32-bit integer. Errors become exceptions.
This is a breaking change for native and JavaScript consumers; regenerate native
bindings against the matching library instead of mixing versions.

Licensed under **AGPL-3.0-only**; see [LICENSE](LICENSE).
