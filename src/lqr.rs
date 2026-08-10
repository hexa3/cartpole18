// lqr controller
use crate::dd::{Mat, DD};
use crate::model::Params;
use nalgebra::{DMatrix, DVector};

// exact linearization around upright: sdot = A s + B u
// (finite differences were too noisy for lots of links)
pub fn linearize(p: &Params) -> (Mat, Mat) {
    let n = p.n_links;
    let d = p.dof();
    let dd = DD::new;
    let mut mu = vec![DD::ZERO; n];
    let mut acc = DD::ZERO;
    for i in (0..n).rev() {
        acc = acc + dd(p.link_mass[i]);
        mu[i] = acc;
    }
    let l: Vec<DD> = p.link_len.iter().map(|&v| dd(v)).collect();

    let mut m0 = Mat::zeros(d, d);
    m0[(0, 0)] = dd(p.cart_mass) + mu[0];
    for j in 0..n {
        m0[(0, 1 + j)] = mu[j] * l[j];
        m0[(1 + j, 0)] = mu[j] * l[j];
        for i in 0..n {
            m0[(1 + i, 1 + j)] = mu[i.max(j)] * l[i] * l[j];
        }
    }

    // gravity and damping
    let mut g = Mat::zeros(d, d);
    let mut c = Mat::zeros(d, d);
    c[(0, 0)] = dd(-p.cart_damping);
    let cj = dd(p.joint_damping);
    for i in 0..n {
        g[(1 + i, 1 + i)] = mu[i] * dd(p.g) * l[i];
        c[(1 + i, 1 + i)] = c[(1 + i, 1 + i)] - cj;
        if i > 0 {
            c[(1 + i, i)] = c[(1 + i, i)] + cj;
        }
        if i + 1 < n {
            c[(1 + i, 1 + i)] = c[(1 + i, 1 + i)] - cj;
            c[(1 + i, 2 + i)] = c[(1 + i, 2 + i)] + cj;
        }
    }
    let mut e0 = Mat::zeros(d, 1);
    e0[(0, 0)] = DD::ONE;

    let minv_g = m0.solve(&g);
    let minv_c = m0.solve(&c);
    let minv_e = m0.solve(&e0);

    let ns = 2 * d;
    let mut a = Mat::zeros(ns, ns);
    let mut b = Mat::zeros(ns, 1);
    for i in 0..d {
        a[(i, d + i)] = DD::ONE;
        for j in 0..d {
            a[(d + i, j)] = minv_g[(i, j)];
            a[(d + i, d + j)] = minv_c[(i, j)];
        }
        b[(d + i, 0)] = minv_e[(i, 0)];
    }
    (a, b)
}

fn to_dmatrix(m: &Mat) -> DMatrix<f64> {
    DMatrix::from_fn(m.rows, m.cols, |i, j| m[(i, j)].to_f64())
}

pub struct Lqr {
    pub k: DVector<f64>,
}

impl Lqr {
    pub fn design(p: &Params, dt: f64) -> Self {
        let (a, b) = linearize(p);
        let a = to_dmatrix(&a);
        let b = to_dmatrix(&b);
        let n = a.nrows();
        // discrete version
        let ad = DMatrix::<f64>::identity(n, n) + &a * dt;
        let bd = &b * dt;

        let mut q = DMatrix::<f64>::zeros(n, n);
        for i in 0..n {
            q[(i, i)] = 1.0;
        }
        for i in 1..p.dof() {
            q[(i, i)] = 100.0;
        }
        let r = 1e-4;

        // riccati: just iterate until it settles
        let mut pm = q.clone();
        for _ in 0..50000 {
            let btpb = (bd.transpose() * &pm * &bd)[(0, 0)] + r;
            let btpa = bd.transpose() * &pm * &ad;
            pm = &q + ad.transpose() * &pm * &ad - btpa.transpose() * &btpa / btpb;
            // keep it symmetric or it blows up
            pm = (&pm + pm.transpose()) * 0.5;
        }

        let btpb = (bd.transpose() * &pm * &bd)[(0, 0)] + r;
        let k_row = bd.transpose() * &pm * &ad / btpb;
        let k = DVector::from_iterator(n, k_row.iter().cloned());
        Lqr { k }
    }

    pub fn control(&self, s: &DVector<f64>) -> f64 {
        -self.k.dot(s)
    }
}
