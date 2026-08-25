use cartpole18::sim::Sim;
use macroquad::prelude::*;

fn window_conf() -> Conf {
    Conf {
        window_title: "cart pendulum".to_owned(),
        window_width: 1280,
        window_height: 900,
        ..Default::default()
    }
}

struct App {
    sim: Sim,
    selected: usize,
    push_strength: f64,
    paused: bool,
}

impl App {
    fn new() -> Self {
        let mut sim = Sim::new();
        sim.reset(0.0175);
        let selected = sim.p.n_links - 1;
        App { sim, selected, push_strength: 1e-6, paused: false }
    }

    fn handle_input(&mut self) {
        let n = self.sim.p.n_links;
        if is_key_pressed(KeyCode::R) {
            self.sim.reset(0.0175);
        }
        if is_key_pressed(KeyCode::Left) {
            self.sim.apply_push(self.selected, -self.push_strength);
        }
        if is_key_pressed(KeyCode::Right) {
            self.sim.apply_push(self.selected, self.push_strength);
        }
        if is_key_pressed(KeyCode::Up) && self.selected < n - 1 {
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
        if self.paused || self.sim.fallen() {
            return;
        }
        let steps = (dt / 0.001) as usize;
        for _ in 0..steps {
            self.sim.step();
        }
    }

    // screen positions of cart and every joint + pixels per metre
    fn layout(&self) -> (Vec<Vec2>, f32, f32) {
        let p = &self.sim.p;
        let total_len: f64 = p.link_len.iter().sum();
        let ground = screen_height() - 110.0;
        let ppm = ((ground - 60.0) as f64 / (total_len * 1.03)) as f32;
        let origin_x = screen_width() * 0.5;
        let to_screen = |x: f64, y: f64| vec2(origin_x + (x as f32) * ppm, ground - 18.0 - (y as f32) * ppm);
        let pts = p.joint_positions(&self.sim.s).iter().map(|&(x, y)| to_screen(x, y)).collect();
        (pts, ppm, ground)
    }

    fn draw(&self, joints: &[Vec2], ppm: f32, ground: f32) {
        clear_background(BLACK);
        let p = &self.sim.p;

        // rail with ticks every 10 cm
        draw_line(0.0, ground, screen_width(), ground, 3.0, GRAY);
        let origin_x = screen_width() * 0.5;
        let first = (-(origin_x / ppm) as f64).floor() as i64;
        let last = ((origin_x / ppm) as f64).ceil() as i64;
        for m in first..=last {
            for k in 0..10 {
                let x = m as f64 + k as f64 * 0.1;
                let sx = origin_x + (x as f32) * ppm;
                let h = if k == 0 { 14.0 } else { 6.0 };
                draw_line(sx, ground, sx, ground + h, 1.0, GRAY);
                if k == 0 {
                    draw_text(format!("{m} m"), sx + 3.0, ground + 28.0, 18.0, GRAY);
                }
            }
        }

        // cart
        let cart = joints[0];
        draw_rectangle(cart.x - 45.0, cart.y - 4.0, 90.0, 26.0, DARKGRAY);

        // links
        for i in 0..p.n_links {
            draw_line(joints[i].x, joints[i].y, joints[i + 1].x, joints[i + 1].y, 4.0, WHITE);
            if i == self.selected {
                draw_circle(joints[i + 1].x, joints[i + 1].y, 6.0, ORANGE);
            } else {
                draw_circle(joints[i + 1].x, joints[i + 1].y, 6.0, BLUE);
            }
        }

        draw_text(&format!("angle = {:.3} deg", self.sim.s[1] * 180.0 / 3.14159), 20.0, 30.0, 24.0, WHITE);
        draw_text(
            &format!("force = {:.2} N (max {} N)", self.sim.u, self.sim.max_force),
            20.0,
            55.0,
            24.0,
            WHITE,
        );
        draw_text(
            &format!("link {} selected, push {:e} N", self.selected + 1, self.push_strength),
            20.0,
            80.0,
            24.0,
            ORANGE,
        );
        if self.sim.fallen() {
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
        let (joints, ppm, ground) = app.layout();
        app.draw(&joints, ppm, ground);
        next_frame().await
    }
}
