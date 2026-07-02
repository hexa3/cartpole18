use macroquad::prelude::*;

#[macroquad::main("cart")]
async fn main() {
    loop {
        clear_background(BLACK);

        next_frame().await
    }
}
