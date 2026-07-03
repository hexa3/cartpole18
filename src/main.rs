use macroquad::prelude::*;

#[macroquad::main("cart")]
async fn main() {
    loop {
        clear_background(BLACK);

        // ground
        draw_line(0.0, 500.0, 800.0, 500.0, 3.0, GRAY);

        // cart
        draw_rectangle(355.0, 470.0, 90.0, 30.0, DARKGRAY);

        next_frame().await
    }
}
