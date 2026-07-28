use cartpole18::lqr;
use cartpole18::model::{self, Params, Push};
use macroquad::prelude::*;
use nalgebra::DVector;

const N: usize = 3;

fn window_conf() -> Conf {
    Conf {
        window_title: "cart pendulum".to_owned(),
        window_width: 1280,
        window_height: 900,
        ..Default::default()
    }
}

#[macroquad::main(window_conf)]
async fn main() {
    let p = Params::uniform(N, 1.0, 0.5, 1.0);
    let d = p.dof();
    let mut s = DVector::<f64>::zeros(p.state_dim());
    for i in 0..N {
        s[1 + i] = 0.02;
    }

    let ctrl = lqr::Lqr::design(&p, 0.001);
    let mut force = 0.0;

    let mut t = 0.0;
    let mut push: Option<Push> = None;
    let mut push_end = 0.0;
    let mut selected = N - 1;
    let mut push_strength = 5.0;

    let mut paused = false;

    loop {
        if is_key_pressed(KeyCode::R) {
            s = DVector::<f64>::zeros(p.state_dim());
            for i in 0..N {
                s[1 + i] = 0.02;
            }
        }
        if is_key_pressed(KeyCode::Left) {
            push = Some(Push { link: selected, force: -push_strength });
            push_end = t + 0.05;
        }
        if is_key_pressed(KeyCode::Right) {
            push = Some(Push { link: selected, force: push_strength });
            push_end = t + 0.05;
        }
        if is_key_pressed(KeyCode::Up) && selected < N - 1 {
            selected += 1;
        }
        if is_key_pressed(KeyCode::Down) && selected > 0 {
            selected -= 1;
        }
        if is_key_pressed(KeyCode::Equal) {
            push_strength *= 1.5;
        }
        if is_key_pressed(KeyCode::Minus) {
            push_strength /= 1.5;
        }
        if is_key_pressed(KeyCode::Space) {
            paused = !paused;
        }

        let mut dt = get_frame_time() as f64;
        if paused {
            dt = 0.0;
        }

        let mut fallen = false;
        for i in 0..N {
            if s[1 + i].abs() > 0.5 {
                fallen = true;
            }
        }
        if fallen {
            dt = 0.0;
        }

        // controller runs at 1 kHz
        let steps = (dt / 0.001) as usize;
        for _ in 0..steps {
            force = ctrl.control(&s);
            if force > 150.0 {
                force = 150.0;
            }
            if force < -150.0 {
                force = -150.0;
            }
            for _ in 0..5 {
                s = model::rk4_step(&p, &s, force, push, 0.001 / 5.0);
            }
            t += 0.001;
            if t >= push_end {
                push = None;
            }
        }

        clear_background(BLACK);

        // ground
        draw_line(0.0, 700.0, 1280.0, 700.0, 3.0, GRAY);

        // cart (100 px per metre)
        let cart_x = 640.0 + s[0] as f32 * 100.0;
        draw_rectangle(cart_x - 45.0, 670.0, 90.0, 30.0, DARKGRAY);

        // links
        let pts = p.joint_positions(&s);
        for i in 0..N {
            let x1 = 640.0 + pts[i].0 as f32 * 100.0;
            let y1 = 670.0 - pts[i].1 as f32 * 100.0;
            let x2 = 640.0 + pts[i + 1].0 as f32 * 100.0;
            let y2 = 670.0 - pts[i + 1].1 as f32 * 100.0;
            draw_line(x1, y1, x2, y2, 4.0, WHITE);
            if i == selected {
                draw_circle(x2, y2, 8.0, ORANGE);
            } else {
                draw_circle(x2, y2, 8.0, BLUE);
            }
        }

        draw_text(&format!("angle = {:.3} deg", s[1] * 180.0 / 3.14159), 20.0, 30.0, 24.0, WHITE);
        draw_text(&format!("force = {:.2} N (max 150 N)", force), 20.0, 55.0, 24.0, WHITE);
        draw_text(&format!("link {} selected, push {:.2} N", selected + 1, push_strength), 20.0, 80.0, 24.0, ORANGE);
        if fallen {
            draw_text("FALLEN - press R", 20.0, 105.0, 24.0, RED);
        }

        next_frame().await
    }
}
