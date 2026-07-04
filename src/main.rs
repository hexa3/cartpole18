use macroquad::prelude::*;

#[macroquad::main("cart")]
async fn main() {
    // cart state in metres
    let mut x: f64 = 0.0;
    let mut v: f64 = 0.0;
    let cart_mass = 1.0;

    let angle = 10.0; // degrees from upright
    let pole_len = 150.0;

    loop {
        let dt = get_frame_time() as f64;

        let mut force = 0.0;
        if is_key_down(KeyCode::Left) {
            force = -5.0;
        }
        if is_key_down(KeyCode::Right) {
            force = 5.0;
        }

        let acc = force / cart_mass;
        v += acc * dt;
        x += v * dt;

        clear_background(BLACK);

        // ground
        draw_line(0.0, 500.0, 800.0, 500.0, 3.0, GRAY);

        // cart (100 px per metre)
        let cart_x = 400.0 + x as f32 * 100.0;
        draw_rectangle(cart_x - 45.0, 470.0, 90.0, 30.0, DARKGRAY);

        // pole
        let tip_x = cart_x + pole_len * f32::sin(angle * 3.14159 / 180.0);
        let tip_y = 470.0 - pole_len * f32::cos(angle * 3.14159 / 180.0);
        draw_line(cart_x, 470.0, tip_x, tip_y, 4.0, WHITE);
        draw_circle(tip_x, tip_y, 8.0, BLUE);

        next_frame().await
    }
}
