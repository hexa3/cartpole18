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

    fn draw(&self) {
        clear_background(BLACK);
        let p = &self.sim.p;

        // ground
        draw_line(0.0, 700.0, 1280.0, 700.0, 3.0, GRAY);

        // cart (100 px per metre)
        let cart_x = 640.0 + self.sim.s[0] as f32 * 100.0;
        draw_rectangle(cart_x - 45.0, 670.0, 90.0, 30.0, DARKGRAY);

        // links
        let pts = p.joint_positions(&self.sim.s);
        for i in 0..p.n_links {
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
        app.draw();
        next_frame().await
    }
}
