use macroquad::prelude::*;

#[macroquad::main("cart")]
async fn main() {
    let mut cart_x = 400.0;
    let angle = 10.0; // degrees from upright
    let pole_len = 150.0;

    loop {
        if is_key_down(KeyCode::Left) {
            cart_x -= 5.0;
        }
        if is_key_down(KeyCode::Right) {
            cart_x += 5.0;
        }

        clear_background(BLACK);

        // ground
        draw_line(0.0, 500.0, 800.0, 500.0, 3.0, GRAY);

        // cart
        draw_rectangle(cart_x - 45.0, 470.0, 90.0, 30.0, DARKGRAY);

        // pole
        let tip_x = cart_x + pole_len * f32::sin(angle * 3.14159 / 180.0);
        let tip_y = 470.0 - pole_len * f32::cos(angle * 3.14159 / 180.0);
        draw_line(cart_x, 470.0, tip_x, tip_y, 4.0, WHITE);
        draw_circle(tip_x, tip_y, 8.0, BLUE);

        next_frame().await
    }
}
