//! Integration tests for the stroke sweep, in physics meters.

use billsim::math::Vec2;
use billsim::{
    Ball, CueStrike, PocketId, SimulationEventType, SimulationOptions, SimulationScenario,
    SweepOptions, SweepStroke, TableSpec, simulate, sweep_strokes,
};

fn scenario(balls: &[(u32, f64, f64)]) -> SimulationScenario {
    SimulationScenario {
        balls: balls
            .iter()
            .map(|&(id, x, y)| Ball {
                id,
                position: Vec2::new(x, y),
            })
            .collect(),
        cue_ball_id: 0,
        strike: CueStrike::new(1.0, 0.0),
        table: TableSpec::default(),
    }
}

fn strokes() -> Vec<SweepStroke> {
    let mut strokes = Vec::new();
    for a in [-0.4, 0.0, 0.4] {
        for b in [-0.5, 0.0, 0.5] {
            for speed in [0.8, 1.7, 3.2] {
                strokes.push(SweepStroke {
                    speed,
                    a,
                    b,
                    phi: None,
                });
            }
        }
    }
    strokes
}

#[test]
fn reports_what_a_full_simulation_of_each_stroke_shows() {
    let scenario = scenario(&[(0, 0.4, 1.0), (1, 0.6, 1.5)]);
    let options = SweepOptions {
        speed_scales: vec![0.93, 1.07],
        path_samples: 16,
    };
    let strokes = strokes();
    let sweep = sweep_strokes(&scenario, 1, PocketId::RightTop, &strokes, &options).unwrap();
    assert!(sweep.feasible);
    assert!(sweep.strokes.len() > strokes.len() / 2);

    for swept in &sweep.strokes {
        let asked = strokes[swept.index];
        assert_eq!(
            (swept.strike.speed, swept.strike.a, swept.strike.b),
            (asked.speed, asked.a, asked.b)
        );
        let mut played = scenario.clone();
        played.strike = swept.strike;
        let run = simulate(&played, SimulationOptions::default()).unwrap();
        assert_eq!(run.potted_ball_ids, vec![1]);
        assert_eq!(run.final_state[0].position, swept.cue_final_position);

        let contact = run
            .events
            .iter()
            .find(|event| event.event_type == SimulationEventType::BallBall)
            .unwrap()
            .time;
        let cushions = run
            .events
            .iter()
            .filter(|event| {
                event.event_type == SimulationEventType::BallCushion
                    && event.ball_ids == [0]
                    && event.time >= contact
            })
            .count();
        assert_eq!(swept.cushions.len(), cushions);

        assert_eq!(swept.cue_path.len(), 16);
        assert!((swept.cue_path[0] - Vec2::new(0.6, 1.5)).norm() < 0.07);
        assert_eq!(*swept.cue_path.last().unwrap(), swept.cue_final_position);
        let chord: f64 = swept
            .cue_path
            .windows(2)
            .map(|pair| (pair[1] - pair[0]).norm())
            .sum();
        assert!(chord <= swept.cue_travel + 1e-9);

        assert_eq!(swept.speed_checks.len(), 2);
        played.strike.speed *= 1.07;
        let faster = simulate(&played, SimulationOptions::default()).unwrap();
        if let Some(finish) = swept.speed_checks[1] {
            assert_eq!(faster.final_state[0].position, finish);
        }
    }
}

#[test]
fn names_the_rails_the_cue_ball_takes() {
    let scenario = scenario(&[(0, 0.635, 1.6), (1, 0.635, 2.1)]);
    let hard = [SweepStroke {
        speed: 3.0,
        a: 0.0,
        b: 0.5,
        phi: None,
    }];
    let sweep = sweep_strokes(
        &scenario,
        1,
        PocketId::RightTop,
        &hard,
        &SweepOptions::default(),
    )
    .unwrap();
    assert_eq!(
        sweep.strokes[0].cushions.first().map(String::as_str),
        Some("top")
    );
}

#[test]
fn keeps_a_given_aim_even_when_it_misses() {
    let scenario = scenario(&[(0, 0.4, 1.0), (1, 0.6, 1.5)]);
    let center = SweepStroke {
        speed: 1.7,
        a: 0.0,
        b: 0.0,
        phi: None,
    };
    let sweep = |phi| {
        sweep_strokes(
            &scenario,
            1,
            PocketId::RightTop,
            &[SweepStroke { phi, ..center }],
            &SweepOptions::default(),
        )
        .unwrap()
        .strokes
    };
    let solved = sweep(None)[0].strike.phi;
    assert!((sweep(Some(solved))[0].strike.phi - solved).abs() < 1e-9);
    assert!(sweep(Some(solved + 10.0)).is_empty());
}

#[test]
fn leaves_out_pots_that_touch_another_ball() {
    let blocked = scenario(&[(0, 0.4, 1.0), (1, 0.6, 1.5), (2, 0.9, 2.0)]);
    let sweep = sweep_strokes(
        &blocked,
        1,
        PocketId::RightTop,
        &strokes(),
        &SweepOptions::default(),
    )
    .unwrap();
    assert!(!sweep.feasible);
    assert!(sweep.strokes.is_empty());
}
