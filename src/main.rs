mod lqr;
mod model;

use macroquad::prelude::*;
use model::Params;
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
        s[1 + i] = 0.05;
    }

    let mut paused = false;

    loop {
        if is_key_pressed(KeyCode::R) {
            s = DVector::<f64>::zeros(p.state_dim());
            for i in 0..N {
                s[1 + i] = 0.05;
            }
        }
        if is_key_pressed(KeyCode::Space) {
            paused = !paused;
        }

        let mut dt = get_frame_time() as f64;
        if paused {
            dt = 0.0;
        }

        // controller: push the cart under the pole
        let mut force = 80.0 * s[1] + 20.0 * s[d + 1] + 2.0 * s[0] + 3.0 * s[d];

        // arrow keys give the cart a nudge
        if is_key_down(KeyCode::Left) {
            force -= 5.0;
        }
        if is_key_down(KeyCode::Right) {
            force += 5.0;
        }
        if force > 150.0 {
            force = 150.0;
        }
        if force < -150.0 {
            force = -150.0;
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

        let h = dt / 10.0;
        for _ in 0..10 {
            s = model::rk4_step(&p, &s, force, h);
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
            draw_circle(x2, y2, 8.0, BLUE);
        }

        draw_text(&format!("angle = {:.3} deg", s[1] * 180.0 / 3.14159), 20.0, 30.0, 24.0, WHITE);
        draw_text(&format!("force = {:.2} N (max 150 N)", force), 20.0, 55.0, 24.0, WHITE);
        if fallen {
            draw_text("FALLEN - press R", 20.0, 80.0, 24.0, RED);
        }

        next_frame().await
    }
}
