use nalgebra::{Matrix6, Vector3, Vector6};

/// 6-state navigation EKF: [px, py, pz, vx, vy, vz] in NED frame (meters, m/s).
pub struct NavEkf {
    pub state: Vector6<f32>,
    pub cov: Matrix6<f32>,
}

impl NavEkf {
    pub fn new() -> Self {
        Self {
            state: Vector6::zeros(),
            cov: Matrix6::identity() * 0.5,
        }
    }

    /// Propagate position & velocity using world-frame linear acceleration.
    pub fn predict(&mut self, accel_ned: Vector3<f32>, dt: f32) {
        let mut f = Matrix6::identity();
        f[(0, 3)] = dt;
        f[(1, 4)] = dt;
        f[(2, 5)] = dt;

        self.state[0] += self.state[3] * dt + 0.5 * accel_ned.x * dt * dt;
        self.state[1] += self.state[4] * dt + 0.5 * accel_ned.y * dt * dt;
        self.state[2] += self.state[5] * dt + 0.5 * accel_ned.z * dt * dt;
        self.state[3] += accel_ned.x * dt;
        self.state[4] += accel_ned.y * dt;
        self.state[5] += accel_ned.z * dt;

        let q = Matrix6::identity() * (0.05 * dt);
        self.cov = f * self.cov * f.transpose() + q;
    }

    /// Fuse downward 1D ToF LiDAR altitude (pz = -altitude).
    pub fn update_tof_altitude(&mut self, range_m: f32) {
        let z_meas = -range_m;
        let r = 0.02_f32;
        let s = self.cov[(2, 2)] + r;
        let k = self.cov.column(2) / s;
        let innov = z_meas - self.state[2];
        self.state += k * innov;
        self.cov[(2, 2)] *= 1.0 - k[2];
    }

    pub fn position_ned(&self) -> Vector3<f32> {
        Vector3::new(self.state[0], self.state[1], self.state[2])
    }

    pub fn velocity_ned(&self) -> Vector3<f32> {
        Vector3::new(self.state[3], self.state[4], self.state[5])
    }
}
