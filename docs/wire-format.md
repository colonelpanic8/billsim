# JSON wire format

All coordinates and physical values use meters, seconds, kilograms, radians
per second, and degrees where a field name says `phi` or `theta`.

## Simulation request

```json
{
  "scenario": {
    "balls": [
      {"id": 0, "position": {"x": 0.4, "y": 1.27}},
      {"id": 1, "position": {"x": 0.9, "y": 1.27}}
    ],
    "cue_ball_id": 0,
    "strike": {
      "speed": 2.0,
      "phi": 0.0,
      "theta": 0.0,
      "a": 0.0,
      "b": 0.0
    },
    "table": {"length": 2.54, "width": 1.27}
  },
  "options": {"trajectory_dt": 0.01}
}
```

`table.ball`, `table.cue`, `table.pocket_table`, and omitted option fields use
Pooltool-compatible defaults. The response is a `ShotProjection`: trajectories,
events, final state, and `potted_ball_ids`. Enum strings use Rust variant names,
for example `"BallCushion"`, `"Rolling"`, and `"Pocketed"`.

## Pot-aim request

```json
{
  "scenario": {"...": "same object as above"},
  "target_ball_id": 1,
  "pocket_id": "RightCenter"
}
```

Pocket IDs are `LeftBottom`, `LeftCenter`, `LeftTop`, `RightBottom`,
`RightCenter`, and `RightTop` in the physics frame. The response contains the
refined and geometric phi, cut angle, precision window, feasibility and
verification flags, and occluding ball IDs.

## Position-search response

`suggest_position_shot_json` returns achievability, counts, and
best/alternate candidates. Each candidate carries the solved strike, the
cue resting position, `robustness` (contiguous speed steps at the same
spin that also succeed), `dwell` (the in-area length of the terminal
approach, presented to players as the landing runway),
`cue_travel_distance`, `cue_cushion_count`, `cue_route` (ordered
player-facing rail labels with consecutive duplicates collapsed), and
`score` — the heuristic leave quality (benefits minus penalties; see
`ScoringWeights` on the request's optional `config.scoring`). The score
only evaluates how reliably and simply the shot reaches the caller's target
area; it does not infer or evaluate a subsequent shot. Scores are comparable
only within a single search.

## Stroke sweep

`sweep_strokes_json` plays a list of strokes at one pot and reports the clean
ones, without ranking them. Use it when the caller has its own idea of a good
shot.

```json
{
  "scenario": {"...": "same object as above"},
  "target_ball_id": 1,
  "pocket_id": "RightCenter",
  "strokes": [
    {"speed": 1.7, "a": 0.0, "b": 0.25},
    {"speed": 1.7, "a": 0.0, "b": 0.25, "phi": 12.5}
  ],
  "options": {"speed_scales": [0.93, 1.07], "path_samples": 32}
}
```

A stroke without `phi` is aimed at the pot. One with `phi` is played as given,
which measures how a pot holds up to an error in the aim. The response has the
geometry of the pot (`feasible`, `cut_angle`, `required_precision`) and, for
each stroke that pots the ball with no scratch and no other contact:

- `index`, the place of the stroke in the request, and the `strike` played;
- `cue_final_position`, and `cue_travel` in meters after contact;
- `cushions`, every rail the cue ball hits after contact, named as in
  `cue_route` but with repeats kept;
- `cue_path`, `path_samples` points from contact to rest, evenly spaced by
  distance; and
- `speed_checks`, where the cue ball stops at each of `speed_scales` with the
  aim unchanged, or `null` when that stroke is not clean.

## Scenario evaluation request

`evaluate_scenario_json` takes a scenario test case — a `PositionRequest`
under `request` plus fuzzy expectations under `expect` — runs the position
search, and returns a `ScenarioReport` grading the result. The case and
report schemas are documented in `scenario-format.md`; the same files live
in `tests/scenarios/` and run under `cargo test`.
