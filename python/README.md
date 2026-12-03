# Wayfind graph builder

Reusable authoring-time topology; the Rust kernel remains the only router.
Python 3.12 and Shapely 2.1 match geometry-based data build pipelines. No site
data, projection, coordinate conversion service or provider comparison is bundled.

- `build_outdoor(ways, entrances, buildings, obstacles, *, to_metric, …)`
  returns topology (without a wire version), metric positions by node and road
  node positions. It merges nearby junctions, splits roads at crossings and
  joins near-dangling roads. `OutdoorPolicy` controls tolerances and makes a
  mapped fence/gate policy opt-in. `pedestrian_crossing` derives a walk-only
  connection from a supplied crossing anchor, never from proximity alone.
- `with_indoor(outdoor, floors, entrances, *, to_metric, from_metric,
  outdoor_height=None, policy=IndoorPolicy())` returns a
  `wayfind-graph/2` artifact and a separate author QA report. Pass no floors to
  encode an outdoor-only graph. The projection takes longitude/latitude to
  metres; its inverse returns WGS84. Heights are walking surfaces in a single
  caller-chosen local datum. Supply the terrain sampler for at-grade checks;
  the default assumes zero outdoor height.

Each floor has a stable `building` identifier, signed nonzero integer
`level`, `height_m` and a GeoJSON `plate`. Rooms supply `id` and
`geometry`; omit `doors` to allow one conservative inferred corridor
contact, or provide one or more mapped door coordinates. An explicit empty
list disallows inference. Cores provide `kind` and `geometry`; for
stairs and lifts, set an explicit common `shaft` when the identity is known.
With no identifier, a unique projected footprint overlap is required. Other
cores, or a core with `connect: false`, are obstructions only. A caller may
instead supply authored `corridors` as GeoJSON lines.

Absent authored corridors, the builder subtracts rooms and obstructions from
the floor plate. Straight rectangular corridors use their centre axis; other
shapes use an in-polygon constrained-Delaunay medial approximation, not an
exact medial axis or a surveyed route. It joins same-shaft adjacent stair
stops and served lift stop pairs. Outdoor entries supply `building`,
`level`, `position` and the known `outdoor_node`; there is no inferred
entrance. Live indoor targets must reach the principal outdoor walk component.
Every candidate floor and its door/core decisions are recorded separately in
QA, including disconnected rooms. Inferred contacts are not measured doors.

Tests: `PYTHONPATH=python python -m unittest discover -s python/tests -v`.
