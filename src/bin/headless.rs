// run the sim without a window and push it around
use cartpole18::sim::{Sim, CTRL_DT};

fn main() {
    let push: f64 = std::env::args().nth(1).map_or(1e-6, |a| a.parse().unwrap());
    let mut sim = Sim::new();
    let n = sim.p.n_links;
    sim.reset(1f64.to_radians());

    let pushes = [(5.0, n - 1, 1.0), (10.0, n / 2, -1.0), (15.0, 0, 1.0), (20.0, 2 * n / 3, -1.0), (25.0, n - 1, -1.0)];
    let mut next = 0;
    let total = 32.0;
    for _ in 0..(total / CTRL_DT) as usize {
        if next < pushes.len() && sim.t >= pushes[next].0 {
            let (_, link, dir) = pushes[next];
            sim.apply_push(link, dir * push);
            println!("t={:5.2}s  push link {:2}", sim.t, link + 1);
            next += 1;
        }
        sim.step();
        if sim.fallen() {
            println!("FELL at t={:.3}s", sim.t);
            return;
        }
    }
    println!("BALANCED for {total}s");
}
