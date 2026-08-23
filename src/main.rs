use cartpole18::lqr::Lqr;
use cartpole18::model::{self, Params, Push};
use macroquad::prelude::*;
use nalgebra::DVector;

const N: usize = 18;

fn window_conf() -> Conf {
    Conf {
        window_title: "cart pendulum".to_owned(),
        window_width: 1280,
        window_height: 900,
        ..Default::default()
    }
}

struct App {
    p: Params,
    ctrl: Lqr,
    s: DVector<f64>,
    t: f64,
    force: f64,
    push: Option<Push>,
    push_end: f64,
    selected: usize,
    push_strength: f64,
    paused: bool,
}

impl App {
    fn new() -> Self {
        let p = Params::tapered(N, 0.03, 0.1, 1.2, 1.0);
        let ctrl = Lqr::design(&p, 0.001);
        let s = DVector::<f64>::zeros(p.state_dim());
        let mut app = App {
            p,
            ctrl,
            s,
            t: 0.0,
            force: 0.0,
            push: None,
            push_end: 0.0,
            selected: N - 1,
            push_strength: 1e-6,
            paused: false,
        };
        app.reset();
        app
    }

    fn reset(&mut self) {
        self.s.fill(0.0);
        for i in 0..N {
            self.s[1 + i] = 0.0175;
        }
        self.t = 0.0;
        self.force = 0.0;
        self.push = None;
    }

    fn fallen(&self) -> bool {
        for i in 0..N {
            if self.s[1 + i].abs() > 0.5 {
                return true;
            }
        }
        false
    }

    fn handle_input(&mut self) {
        if is_key_pressed(KeyCode::R) {
            self.reset();
        }
        if is_key_pressed(KeyCode::Left) {
            self.push = Some(Push { link: self.selected, force: -self.push_strength });
            self.push_end = self.t + 0.05;
        }
        if is_key_pressed(KeyCode::Right) {
            self.push = Some(Push { link: self.selected, force: self.push_strength });
            self.push_end = self.t + 0.05;
        }
        if is_key_pressed(KeyCode::Up) && self.selected < N - 1 {
            self.selected += 1;
        }
        if is_key_pressed(KeyCode::Down) && self.selected > 0 {
            self.selected -= 1;
        }
        if is_key_pressed(KeyCode::Equal) {
            self.push_strength *= 1.5;
        }
        if is_key_pressed(KeyCode::Minus) {
            self.push_strength /= 1.5;
        }
        if is_key_pressed(KeyCode::Space) {
            self.paused = !self.paused;
        }
    }

    fn advance(&mut self, dt: f64) {
        if self.paused || self.fallen() {
            return;
        }
        // controller runs at 1 kHz
        let steps = (dt / 0.001) as usize;
        for _ in 0..steps {
            self.force = self.ctrl.control(&self.s);
            if self.force > 150.0 {
                self.force = 150.0;
            }
            if self.force < -150.0 {
                self.force = -150.0;
            }
            for _ in 0..5 {
                self.s = model::rk4_step(&self.p, &self.s, self.force, self.push, 0.001 / 5.0);
            }
            self.t += 0.001;
            if self.t >= self.push_end {
                self.push = None;
            }
        }
    }

    fn draw(&self) {
        clear_background(BLACK);

        // ground
        draw_line(0.0, 700.0, 1280.0, 700.0, 3.0, GRAY);

        // cart (100 px per metre)
        let cart_x = 640.0 + self.s[0] as f32 * 100.0;
        draw_rectangle(cart_x - 45.0, 670.0, 90.0, 30.0, DARKGRAY);

        // links
        let pts = self.p.joint_positions(&self.s);
        for i in 0..N {
            let x1 = 640.0 + pts[i].0 as f32 * 100.0;
            let y1 = 670.0 - pts[i].1 as f32 * 100.0;
            let x2 = 640.0 + pts[i + 1].0 as f32 * 100.0;
            let y2 = 670.0 - pts[i + 1].1 as f32 * 100.0;
            draw_line(x1, y1, x2, y2, 4.0, WHITE);
            if i == self.selected {
                draw_circle(x2, y2, 8.0, ORANGE);
            } else {
                draw_circle(x2, y2, 8.0, BLUE);
            }
        }

        draw_text(&format!("angle = {:.3} deg", self.s[1] * 180.0 / 3.14159), 20.0, 30.0, 24.0, WHITE);
        draw_text(&format!("force = {:.2} N (max 150 N)", self.force), 20.0, 55.0, 24.0, WHITE);
        draw_text(
            &format!("link {} selected, push {:.2} N", self.selected + 1, self.push_strength),
            20.0,
            80.0,
            24.0,
            ORANGE,
        );
        if self.fallen() {
            draw_text("FALLEN - press R", 20.0, 105.0, 24.0, RED);
        }
    }
}

#[macroquad::main(window_conf)]
async fn main() {
    let mut app = App::new();
    loop {
        app.handle_input();
        app.advance(get_frame_time() as f64);
        app.draw();
        next_frame().await
    }
}
