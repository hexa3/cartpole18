# cartpole18

an 18-link inverted pendulum balanced on a cart by **one** linear motor. written in Rust, runs in ur browser

**[▶ Try the live demo](https://cartpole18.netlify.app)** · [writeup](https://sheheryar.xyz/cartpole18/) · [all my projects](https://sheheryar.xyz/projects)

<img src="docs/live-demo.png" width="900" alt="The live demo: a cart on a track with an 18-link chain standing straight up, live readouts of cart position, motor force and max link tilt, and the key list in the corner">

*the live demo, 0.12 seconds in. click the canvas first, then use the keys below*

## What is it?

the normal cartpole is one stick on a cart. this is 18 sticks, stacked, all hinged, and the only thing holding them up is a motor sliding the cart left and right. u can push any link and watch it fight its way back to straight.

the sim integrates the full nonlinear equations of motion. the controller is a 1 kHz LQR, designed in double-double arithmetic (about 32 digits) because normal 64-bit floats arent enough to solve for an 18-link chain.

## Why 18?

cuz the gains get silly fast. a *uniform* 18-link chain needs LQR gains around 1e14 and gets knocked over by pushes under a nanonewton. so the links taper: each one is 1.2x longer and heavier than the one below it, from 3 cm / 0.1 kg at the cart up to 67 cm / 2.2 kg at the top. that keeps the problem well posed.

even then, an 18-link chain amplifies everything. a ~1 µN, 50 ms push bends it a few degrees. it survives up to roughly 2.4 µN with a 150 N motor limit.

<img src="docs/push-test.png" width="900" alt="Three plots over 32 seconds: max link tilt, motor force and cart position. The chain starts leaning 1 degree and settles, then pushes on link 10 and link 13 cause a few degrees of wobble that settle within about 2 seconds">

*real output from the headless test: start leaning 1°, then five 1 µN pushes. the pushes on the middle links (10 and 13) are the ones that really shake it. the cart wanders up to 60 cm to catch the first lean*

## Features

- full nonlinear 18-link dynamics with RK4
- LQR in double-double precision: analytic linearization, ZOH discretization, Riccati solve with structured doubling
- force-limited motor (150 N)
- push any link, random gusts, slow motion
- "exaggerate bends" mode (x5 / x20, drawing only), cuz the real bends are tiny
- runs natively or in the browser through WebAssembly ([macroquad](https://macroquad.rs/))

## Controls

| key | what it does |
|---|---|
| ← / → | push the selected link (50 ms pulse) |
| ↑ / ↓ or click a joint | select link |
| + / − | push strength |
| G | random gusts |
| V | exaggerate bends x5 / x20 (drawing only) |
| S | slow motion |
| Space | pause |
| R | reset |

it balances from a small lean (1°). it does *not* swing up from hanging, thats a whole other problem.

## Running it

needs [Rust](https://rustup.rs/).

```sh
cargo run --release                     # interactive viewer
cargo run --release --bin headless      # the scripted lean + push test from the plot
```

## Layout

| file | what it is |
|---|---|
| [`src/model.rs`](src/model.rs) | nonlinear dynamics, RK4 |
| [`src/dd.rs`](src/dd.rs) | double-double arithmetic and dense matrices |
| [`src/lqr.rs`](src/lqr.rs) | linearization, ZOH discretization, Riccati solve |
| [`src/sim.rs`](src/sim.rs) | closed loop with the force-limited motor |
| [`src/main.rs`](src/main.rs) | macroquad viewer |
| [`src/bin/headless.rs`](src/bin/headless.rs) | scripted test, no window |

## Contact

if u have any questions [email me](mailto:hello@sheheryar.xyz) :)

---

[home](https://sheheryar.xyz) · [all projects](https://sheheryar.xyz/projects)
