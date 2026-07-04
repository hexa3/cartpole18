use macroquad::prelude::*;

#[macroquad::main("cart")]
async fn main() {
    let mut cart_x = 400.0;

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

        next_frame().await
    }
}
