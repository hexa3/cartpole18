use macroquad::prelude::*;

fn window_conf() -> Conf {
    Conf {
        window_title: "cart pendlum".to_owned(),
        window_width: 1280,
        window_height: 900,
        ..Default::default()
    }
}

#[macroquad::main(window_conf)]
async fn main() {
    // cart state in metres
    let mut x: f64 = 0.0;
    let mut v: f64 = 0.0;
    let cart_mass = 1.0;

    // pendulum, angle from upright in radians
    let mut th: f64 = 0.1;
    let mut w: f64 = 0.0;
    let m = 0.5;
    let l = 1.5;
    let g = 9.81;

    let mut paused = false;

    loop {
        if is_key_pressed(KeyCode::R) {
            x = 0.0;
            v = 0.0;
            th = 0.1;
            w = 0.0;
        }
        if is_key_pressed(KeyCode::Space) {
            paused = !paused;
        }

        let mut dt = get_frame_time() as f64;
        if paused {
            dt = 0.0;
        }

        // controller: push the cart under the pole
        let mut force = 80.0 * th + 20.0 * w + 2.0 * x + 3.0 * v;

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

        let fallen = th.abs() > 0.5;
        if fallen {
            dt = 0.0;
        }

        // equations of motion (point mass on massless rod)
        // (M+m) xdd + m l cos(th) thdd = F + m l sin(th) w^2
        // m l cos(th) xdd + m l^2 thdd = m g l sin(th)
        let a11 = cart_mass + m;
        let a12 = m * l * th.cos();
        let a22 = m * l * l;
        let b1 = force + m * l * th.sin() * w * w;
        let b2 = m * g * l * th.sin();
        let det = a11 * a22 - a12 * a12;
        let xdd = (b1 * a22 - a12 * b2) / det;
        let thdd = (a11 * b2 - a12 * b1) / det;

        v += xdd * dt;
        x += v * dt;
        w += thdd * dt;
        th += w * dt;
        println!("th = {} w = {}", th, w);

        clear_background(BLACK);

        // ground
        draw_line(0.0, 700.0, 1280.0, 700.0, 3.0, GRAY);

        // cart (100 px per metre)
        let cart_x = 640.0 + x as f32 * 100.0;
        draw_rectangle(cart_x - 45.0, 670.0, 90.0, 30.0, DARKGRAY);

        // pole
        let tip_x = cart_x + (l * th.sin()) as f32 * 100.0;
        let tip_y = 670.0 - (l * th.cos()) as f32 * 100.0;
        draw_line(cart_x, 670.0, tip_x, tip_y, 4.0, WHITE);
        draw_circle(tip_x, tip_y, 8.0, BLUE);

        draw_text(&format!("angle = {:.3} deg", th * 180.0 / 3.14159), 20.0, 30.0, 24.0, WHITE);
        draw_text(&format!("force = {:.2} N (max 150 N)", force), 20.0, 55.0, 24.0, WHITE);
        if fallen {
            draw_text("FALLEN - press R", 20.0, 80.0, 24.0, RED);
        }

        next_frame().await
    }
}
