// physics for cart + n link pendulum
// state s = [x, th1..thN, v, w1..wN], angles from upright

use nalgebra::{DMatrix, DVector};

#[derive(Clone, Debug)]
pub struct Params {
    pub n_links: usize,
    pub cart_mass: f64,
    pub link_mass: Vec<f64>,
    pub link_len: Vec<f64>,
    pub g: f64,
    pub cart_damping: f64,
    pub joint_damping: f64,
}

impl Params {
    pub fn uniform(n: usize, link_len: f64, link_mass: f64, cart_mass: f64) -> Self {
        Self {
            n_links: n,
            cart_mass,
            link_mass: vec![link_mass; n],
            link_len: vec![link_len; n],
            g: 9.81,
            cart_damping: 0.05,
            joint_damping: 1e-4,
        }
    }

    // links get bigger going up: link i is l0*ratio^i long and m0*ratio^i heavy.
    // uniform 18 links needs crazy gains (1e14) and any tiny push knocks it over
    pub fn tapered(n: usize, l0: f64, m0: f64, ratio: f64, cart_mass: f64) -> Self {
        let mut p = Self::uniform(n, l0, m0, cart_mass);
        for i in 0..n {
            p.link_len[i] = l0 * ratio.powi(i as i32);
            p.link_mass[i] = m0 * ratio.powi(i as i32);
        }
        p
    }

    pub fn dof(&self) -> usize {
        self.n_links + 1
    }

    pub fn state_dim(&self) -> usize {
        2 * self.dof()
    }

    // mass of everything above link i (including i)
    fn tail_masses(&self) -> Vec<f64> {
        let mut tmp = vec![0.0; self.n_links];
        for i in 0..self.n_links {
            for j in i..self.n_links {
                tmp[i] += self.link_mass[j];
            }
        }
        tmp
    }

    pub fn joint_positions(&self, s: &DVector<f64>) -> Vec<(f64, f64)> {
        let mut pts = Vec::new();
        let (mut px, mut py) = (s[0], 0.0);
        pts.push((px, py));
        for i in 0..self.n_links {
            px += self.link_len[i] * s[1 + i].sin();
            py += self.link_len[i] * s[1 + i].cos();
            pts.push((px, py));
        }
        pts
    }
}

// sideways push on the mass at the end of `link`
#[derive(Clone, Copy, Debug)]
pub struct Push {
    pub link: usize,
    pub force: f64,
}

pub fn deriv(p: &Params, s: &DVector<f64>, u: f64, push: Option<Push>) -> DVector<f64> {
    let n = p.n_links;
    let d = p.dof();
    let tmp = p.tail_masses();
    let l = &p.link_len;

    // M * qdd = rhs
    let mut aa = DMatrix::<f64>::zeros(d, d);
    let mut thing = DVector::<f64>::zeros(d);
    aa[(0, 0)] = p.cart_mass + tmp[0];
    thing[0] = u - p.cart_damping * s[d];
    for j in 0..n {
        aa[(0, 1 + j)] = tmp[j] * l[j] * s[1 + j].cos();
        aa[(1 + j, 0)] = aa[(0, 1 + j)];
        thing[0] += tmp[j] * l[j] * s[1 + j].sin() * s[d + 1 + j] * s[d + 1 + j];
    }
    for i in 0..n {
        for j in 0..n {
            let c = tmp[i.max(j)] * l[i] * l[j];
            aa[(1 + i, 1 + j)] = c * (s[1 + i] - s[1 + j]).cos();
            thing[1 + i] -= c * (s[1 + i] - s[1 + j]).sin() * s[d + 1 + j] * s[d + 1 + j];
        }
        thing[1 + i] += tmp[i] * p.g * l[i] * s[1 + i].sin();

        // joint friction works on the relative rates
        let below = if i == 0 { 0.0 } else { s[d + i] };
        thing[1 + i] -= p.joint_damping * (s[d + 1 + i] - below);
        if i + 1 < n {
            thing[1 + i] += p.joint_damping * (s[d + 2 + i] - s[d + 1 + i]);
        }
    }
    if let Some(push) = push {
        // virtual work of the push force
        thing[0] += push.force;
        for i in 0..=push.link {
            thing[1 + i] += push.force * l[i] * s[1 + i].cos();
        }
    }

    // M should always be positive definite, if not the sim already blew up
    let qdd = match aa.cholesky() {
        Some(ch) => ch.solve(&thing),
        None => DVector::from_element(d, f64::NAN),
    };

    let mut ds = DVector::<f64>::zeros(2 * d);
    for i in 0..d {
        ds[i] = s[d + i];
        ds[d + i] = qdd[i];
    }
    ds
}

pub fn rk4_step(p: &Params, s: &DVector<f64>, u: f64, push: Option<Push>, dt: f64) -> DVector<f64> {
    let k1 = deriv(p, s, u, push);
    let k2 = deriv(p, &(s + &k1 * (dt / 2.0)), u, push);
    let k3 = deriv(p, &(s + &k2 * (dt / 2.0)), u, push);
    let k4 = deriv(p, &(s + &k3 * dt), u, push);
    s + (k1 + k2 * 2.0 + k3 * 2.0 + k4) * (dt / 6.0)
}
