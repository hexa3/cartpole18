// lqr controller
use crate::model::{self, Params};
use nalgebra::{DMatrix, DVector};

// linearize around upright by poking each state a little bit
pub fn linearize(p: &Params) -> (DMatrix<f64>, DMatrix<f64>) {
    let n = p.state_dim();
    let eps = 1e-6;
    let s0 = DVector::<f64>::zeros(n);
    let f0 = model::deriv(p, &s0, 0.0, None);
    let mut a = DMatrix::<f64>::zeros(n, n);
    for j in 0..n {
        let mut s1 = s0.clone();
        s1[j] += eps;
        let f1 = model::deriv(p, &s1, 0.0, None);
        for i in 0..n {
            a[(i, j)] = (f1[i] - f0[i]) / eps;
        }
    }
    let mut b = DMatrix::<f64>::zeros(n, 1);
    let f1 = model::deriv(p, &s0, eps, None);
    for i in 0..n {
        b[(i, 0)] = (f1[i] - f0[i]) / eps;
    }
    (a, b)
}

pub struct Lqr {
    pub k: DVector<f64>,
}

impl Lqr {
    pub fn design(p: &Params, dt: f64) -> Self {
        let (a, b) = linearize(p);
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
