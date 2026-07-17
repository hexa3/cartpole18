use macroquad::prelude::*;
use nalgebra::{DMatrix, DVector};

const N: usize = 2;

fn window_conf() -> Conf {
    Conf {
        window_title: "cart pendlum".to_owned(),
        window_width: 1280,
        window_height: 900,
        ..Default::default()
    }
}

fn deriv(s: &DVector<f64>, force: f64, link_mass: &[f64], link_len: &[f64], cart_mass: f64, g: f64) -> DVector<f64> {
    let d = N + 1;
    let cart_damping = 0.05;
    let joint_damping = 1e-4;

    // mass of everything above link i (including i)
    let mut tmp = vec![0.0; N];
    for i in 0..N {
        for j in i..N {
            tmp[i] += link_mass[j];
        }
    }

    // M * qdd = rhs
    let mut aa = DMatrix::<f64>::zeros(d, d);
    let mut thing = DVector::<f64>::zeros(d);
    aa[(0, 0)] = cart_mass + tmp[0];
    thing[0] = force - cart_damping * s[d];
    for j in 0..N {
        aa[(0, 1 + j)] = tmp[j] * link_len[j] * s[1 + j].cos();
        aa[(1 + j, 0)] = aa[(0, 1 + j)];
        thing[0] += tmp[j] * link_len[j] * s[1 + j].sin() * s[d + 1 + j] * s[d + 1 + j];
    }
    for i in 0..N {
        for j in 0..N {
            let c = tmp[i.max(j)] * link_len[i] * link_len[j];
            aa[(1 + i, 1 + j)] = c * (s[1 + i] - s[1 + j]).cos();
            thing[1 + i] -= c * (s[1 + i] - s[1 + j]).sin() * s[d + 1 + j] * s[d + 1 + j];
        }
        thing[1 + i] += tmp[i] * g * link_len[i] * s[1 + i].sin();
        thing[1 + i] -= joint_damping * s[d + 1 + i];
    }
    let qdd = aa.lu().solve(&thing).unwrap();

    let mut ds = DVector::<f64>::zeros(2 * d);
    for i in 0..d {
        ds[i] = s[d + i];
        ds[d + i] = qdd[i];
    }
    ds
}

#[macroquad::main(window_conf)]
async fn main() {
    let cart_mass = 1.0;
    let link_mass = vec![0.5; N];
    let link_len = vec![1.0; N];
    let g = 9.81;

    // state: [x, th1..thN, v, w1..wN]
    let d = N + 1;
    let mut s = DVector::<f64>::zeros(2 * d);
    for i in 0..N {
        s[1 + i] = 0.05;
    }

    let mut paused = false;

    loop {
        if is_key_pressed(KeyCode::R) {
            s = DVector::<f64>::zeros(2 * d);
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
            let k1 = deriv(&s, force, &link_mass, &link_len, cart_mass, g);
            let k2 = deriv(&(&s + &k1 * (h / 2.0)), force, &link_mass, &link_len, cart_mass, g);
            let k3 = deriv(&(&s + &k2 * (h / 2.0)), force, &link_mass, &link_len, cart_mass, g);
            let k4 = deriv(&(&s + &k3 * h), force, &link_mass, &link_len, cart_mass, g);
            s = &s + (k1 + k2 * 2.0 + k3 * 2.0 + k4) * (h / 6.0);
        }

        clear_background(BLACK);

        // ground
        draw_line(0.0, 700.0, 1280.0, 700.0, 3.0, GRAY);

        // cart (100 px per metre)
        let cart_x = 640.0 + s[0] as f32 * 100.0;
        draw_rectangle(cart_x - 45.0, 670.0, 90.0, 30.0, DARKGRAY);

        // links
        let mut x2 = cart_x;
        let mut y2 = 670.0;
        for i in 0..N - 1 {
            let nx = x2 + (link_len[i] * s[1 + i].sin()) as f32 * 100.0;
            let ny = y2 - (link_len[i] * s[1 + i].cos()) as f32 * 100.0;
            draw_line(x2, y2, nx, ny, 4.0, WHITE);
            draw_circle(nx, ny, 8.0, BLUE);
            x2 = nx;
            y2 = ny;
        }

        draw_text(&format!("angle = {:.3} deg", s[1] * 180.0 / 3.14159), 20.0, 30.0, 24.0, WHITE);
        draw_text(&format!("force = {:.2} N (max 150 N)", force), 20.0, 55.0, 24.0, WHITE);
        if fallen {
            draw_text("FALLEN - press R", 20.0, 80.0, 24.0, RED);
        }

        next_frame().await
    }
}
