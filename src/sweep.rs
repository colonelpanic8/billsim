//! Batch evaluation of candidate strokes for one pot.
//!
//! Where [`suggest_position_shot`](crate::suggest_position_shot) searches for
//! strokes that reach a given area and ranks them itself, a sweep reports how
//! every requested stroke turns out and leaves the choice to the caller. It
//! exists so that a caller with its own ranking makes one call across a
//! language boundary instead of several per stroke.

use serde::{Deserialize, Serialize};

use crate::aiming::{AimError, compute_pot_aim_seeded, geometric_pot_feasibility};
use crate::math::Vec2;
use crate::model::{
    BallId, CueStrike, PocketId, ShotProjection, SimulationEvent, SimulationEventType,
    SimulationOptions, SimulationScenario, TableSpec,
};
use crate::position::{
    ball_pocketed, potted_in_pocket, rail_label, search_limit_exceeded, sole_contact_is_cue_target,
};
use crate::simulation::{SimulationError, simulate};

/// Seconds between the points a path is measured on.
const PATH_DT: f64 = 0.01;

/// A stroke to try. Without `phi` the aim is solved for the pot.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Serialize)]
pub struct SweepStroke {
    pub speed: f64,
    pub a: f64,
    pub b: f64,
    #[serde(default)]
    pub phi: Option<f64>,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
#[serde(default)]
pub struct SweepOptions {
    /// Each clean stroke is played again at these multiples of its speed,
    /// without aiming again.
    pub speed_scales: Vec<f64>,
    /// Points to return along the cue ball's path after contact.
    pub path_samples: usize,
}

impl Default for SweepOptions {
    fn default() -> Self {
        Self {
            speed_scales: Vec::new(),
            path_samples: 32,
        }
    }
}

/// A stroke that potted the ball with no other contact and no scratch.
#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
pub struct SweptStroke {
    /// Position of the stroke in the request.
    pub index: usize,
    pub strike: CueStrike,
    pub cue_final_position: Vec2,
    /// Meters the cue ball travels after contact.
    pub cue_travel: f64,
    /// Every rail the cue ball hits after the target, named as in
    /// [`cue_route`](crate::PositionShotCandidate::cue_route).
    pub cushions: Vec<String>,
    /// The cue ball's path after contact, evenly spaced by distance.
    pub cue_path: Vec<Vec2>,
    /// For each of `speed_scales`, where the cue ball stops, or `None` when
    /// that stroke is no longer clean.
    pub speed_checks: Vec<Option<Vec2>>,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
pub struct StrokeSweep {
    /// Whether the pot is geometrically on. Nothing is simulated when not.
    pub feasible: bool,
    pub cut_angle: f64,
    pub required_precision: f64,
    pub strokes: Vec<SweptStroke>,
}

/// Play every stroke at `target_ball_id` into `pocket_id` and report the
/// clean ones.
///
/// The scenario's `strike` is ignored except for `theta`. A stroke that
/// exceeds a simulation safety limit counts as a miss.
///
/// # Errors
///
/// Returns [`AimError`] for an invalid scenario, target or stroke.
pub fn sweep_strokes(
    scenario: &SimulationScenario,
    target_ball_id: BallId,
    pocket_id: PocketId,
    strokes: &[SweepStroke],
    options: &SweepOptions,
) -> Result<StrokeSweep, AimError> {
    let pot = geometric_pot_feasibility(scenario, target_ball_id, pocket_id)?;
    let mut sweep = StrokeSweep {
        feasible: pot.feasible,
        cut_angle: pot.cut_angle,
        required_precision: pot.required_precision,
        strokes: Vec::new(),
    };
    if !pot.feasible {
        return Ok(sweep);
    }

    let mut played = scenario.clone();
    let mut seed_phi = None;
    for (index, stroke) in strokes.iter().enumerate() {
        played.strike.speed = stroke.speed;
        played.strike.a = stroke.a;
        played.strike.b = stroke.b;
        if let Some(phi) = stroke.phi {
            played.strike.phi = phi.rem_euclid(360.0);
        } else {
            match compute_pot_aim_seeded(&played, target_ball_id, pocket_id, seed_phi) {
                Ok(aim) if aim.potted => {
                    played.strike.phi = aim.phi;
                    seed_phi = Some(aim.phi);
                }
                Ok(_) => continue,
                Err(AimError::Simulation(error)) if search_limit_exceeded(&error) => {
                    seed_phi = None;
                    continue;
                }
                Err(error) => return Err(error),
            }
        }

        let Some(run) = play_clean(&played, target_ball_id, pocket_id, PATH_DT)? else {
            continue;
        };
        let contact = run
            .events
            .iter()
            .find(|event| event.event_type == SimulationEventType::BallBall)
            .map_or(0.0, |event| event.time);
        let path = path_after(&run, played.cue_ball_id, contact);

        let mut speed_checks = Vec::with_capacity(options.speed_scales.len());
        for scale in &options.speed_scales {
            let mut varied = played.clone();
            varied.strike.speed *= scale;
            speed_checks.push(
                play_clean(&varied, target_ball_id, pocket_id, f64::MAX)?
                    .map(|run| cue_final(&run, varied.cue_ball_id)),
            );
        }

        sweep.strokes.push(SweptStroke {
            index,
            strike: played.strike,
            cue_final_position: cue_final(&run, played.cue_ball_id),
            cue_travel: length(&path),
            cushions: cushions_after(&run.events, played.cue_ball_id, contact, &played.table),
            cue_path: evenly_spaced(&path, options.path_samples),
            speed_checks,
        });
    }
    Ok(sweep)
}

fn play_clean(
    scenario: &SimulationScenario,
    target_ball_id: BallId,
    pocket_id: PocketId,
    trajectory_dt: f64,
) -> Result<Option<ShotProjection>, SimulationError> {
    let options = SimulationOptions {
        trajectory_dt,
        ..SimulationOptions::default()
    };
    let run = match simulate(scenario, options) {
        Ok(run) => run,
        Err(error) if search_limit_exceeded(&error) => return Ok(None),
        Err(error) => return Err(error),
    };
    let clean = potted_in_pocket(&run, target_ball_id, pocket_id)
        && !ball_pocketed(&run, scenario.cue_ball_id)
        && sole_contact_is_cue_target(&run, scenario.cue_ball_id, target_ball_id);
    Ok(clean.then_some(run))
}

fn cue_final(run: &ShotProjection, cue_ball_id: BallId) -> Vec2 {
    run.final_state
        .iter()
        .find(|state| state.ball_id == cue_ball_id)
        .map(|state| state.position)
        .unwrap_or_default()
}

fn path_after(run: &ShotProjection, cue_ball_id: BallId, contact: f64) -> Vec<Vec2> {
    let Some(trajectory) = run
        .trajectories
        .iter()
        .find(|trajectory| trajectory.ball_id == cue_ball_id)
    else {
        return Vec::new();
    };
    let points = &trajectory.points;
    let first = points
        .iter()
        .position(|point| point.time >= contact)
        .unwrap_or(points.len() - 1);
    let before = &points[first.saturating_sub(1)];
    let after = &points[first];
    let span = after.time - before.time;
    let along = if span > 0.0 {
        ((contact - before.time) / span).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let mut path = vec![before.position + (after.position - before.position) * along];
    path.extend(points[first..].iter().map(|point| point.position));
    path
}

fn length(path: &[Vec2]) -> f64 {
    path.windows(2).map(|pair| (pair[1] - pair[0]).norm()).sum()
}

fn evenly_spaced(path: &[Vec2], count: usize) -> Vec<Vec2> {
    let (Some(&start), Some(&end)) = (path.first(), path.last()) else {
        return Vec::new();
    };
    if count < 2 {
        return vec![end; count];
    }
    #[allow(clippy::cast_precision_loss)]
    let step = length(path) / (count - 1) as f64;
    let mut samples = vec![start];
    let mut walked = 0.0;
    let mut next = step;
    for pair in path.windows(2) {
        let segment = (pair[1] - pair[0]).norm();
        while samples.len() < count - 1 && segment > 0.0 && next <= walked + segment {
            samples.push(pair[0] + (pair[1] - pair[0]) * ((next - walked) / segment));
            next += step;
        }
        walked += segment;
    }
    samples.resize(count, end);
    samples
}

fn cushions_after(
    events: &[SimulationEvent],
    cue_ball_id: BallId,
    contact: f64,
    table: &TableSpec,
) -> Vec<String> {
    events
        .iter()
        .filter(|event| {
            event.event_type == SimulationEventType::BallCushion
                && event.ball_ids.contains(&cue_ball_id)
                && event.time >= contact
        })
        .filter_map(|event| event.position)
        .map(|position| rail_label(position, table).to_owned())
        .collect()
}
