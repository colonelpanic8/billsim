//! Portable, headless billiards simulation for Railbird.
//!
//! The public model deliberately mirrors the narrow data boundary used by
//! Railbird Shot Lab while keeping all coordinates in the physics frame and SI
//! units. Image-space conversion belongs in consumers of this crate.

pub mod aiming;
mod detection;
pub mod ffi;
pub mod math;
pub mod model;
pub mod physics;
pub mod position;
pub mod scenario;
pub mod simulation;
pub mod sweep;
mod table;

pub use aiming::{
    AimError, PotAim, PotFeasibility, compute_pot_aim, compute_pot_aim_seeded,
    geometric_pot_feasibility,
};
pub use ffi::{
    AimRequest, FfiError, PositionRequest, SimulationRequest, SweepRequest, compute_pot_aim_json,
    evaluate_scenario_json, simulate_json, suggest_position_shot_json, sweep_strokes_json,
};
pub use position::{
    PositionError, PositionSearchConfig, PositionShotCandidate, PositionSuggestion, ScoreBreakdown,
    ScoringWeights, suggest_position_shot,
};
pub use scenario::{
    ExpectedShot, ExpectedShotOutcome, ScenarioCase, ScenarioExpectations, ScenarioReport,
    ShotTolerances, evaluate_scenario,
};

#[cfg(feature = "uniffi-bindings")]
uniffi::setup_scaffolding!();
pub use model::{
    Ball, BallId, BallParams, BallState, BallTrajectory, BallVelocity, CueSpecs, CueStrike,
    MotionState, PocketId, PocketTableParams, ShotProjection, SimulationEvent, SimulationEventType,
    SimulationOptions, SimulationScenario, TableSpec, TrajectoryPoint,
};
pub use simulation::{SimulationError, simulate};
pub use sweep::{StrokeSweep, SweepOptions, SweepStroke, SweptStroke, sweep_strokes};
