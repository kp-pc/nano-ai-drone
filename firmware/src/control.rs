/// 2 kHz cascaded attitude/rate PID controller and quadrotor X-mixer.
pub struct PidAxis {
    pub kp: f32,
    pub ki: f32,
    pub kd: f32,
    integral: f32,
    prev_err: f32,
    i_limit: f32,
}

impl PidAxis {
    pub const fn new(kp: f32, ki: f32, kd: f32, i_limit: f32) -> Self {
        Self {
            kp,
            ki,
            kd,
            integral: 0.0,
            prev_err: 0.0,
            i_limit,
        }
    }

    pub fn reset(&mut self) {
        self.integral = 0.0;
        self.prev_err = 0.0;
    }

    pub fn update(&mut self, setpoint: f32, measured: f32, dt: f32) -> f32 {
        let err = setpoint - measured;
        self.integral = (self.integral + err * dt).clamp(-self.i_limit, self.i_limit);
        let deriv = (err - self.prev_err) / dt.max(1e-5);
        self.prev_err = err;
        (self.kp * err + self.ki * self.integral + self.kd * deriv).clamp(-1.0, 1.0)
    }
}

pub struct FlightControllerLoop {
    pub roll_rate_pid: PidAxis,
    pub pitch_rate_pid: PidAxis,
    pub yaw_rate_pid: PidAxis,
    pub armed: bool,
}

impl FlightControllerLoop {
    pub const fn new() -> Self {
        Self {
            roll_rate_pid: PidAxis::new(0.14, 0.25, 0.0025, 0.3),
            pitch_rate_pid: PidAxis::new(0.14, 0.25, 0.0025, 0.3),
            yaw_rate_pid: PidAxis::new(0.22, 0.30, 0.0, 0.3),
            armed: false,
        }
    }

    pub fn set_armed(&mut self, armed: bool) {
        if !armed {
            self.roll_rate_pid.reset();
            self.pitch_rate_pid.reset();
            self.yaw_rate_pid.reset();
        }
        self.armed = armed;
    }

    /// Run one 2 kHz (dt = 0.0005 s) rate-control step and X-mix to 4 DShot600 motor commands (48..=2047).
    /// Motor order: [FrontRight(CCW), RearRight(CW), RearLeft(CCW), FrontLeft(CW)]
    pub fn step(
        &mut self,
        rate_sp_rps: [f32; 3],
        gyro_rps: [f32; 3],
        thrust_norm: f32,
        dt: f32,
    ) -> [u16; 4] {
        if !self.armed {
            return [0; 4];
        }

        let r = self.roll_rate_pid.update(rate_sp_rps[0], gyro_rps[0], dt);
        let p = self.pitch_rate_pid.update(rate_sp_rps[1], gyro_rps[1], dt);
        let y = self.yaw_rate_pid.update(rate_sp_rps[2], gyro_rps[2], dt);
        let t = thrust_norm.clamp(0.0, 1.0);

        // Standard Betaflight/PX4 X-mixer
        let m = [
            t - r + p + y, // M1: Front-Right (CCW)
            t - r - p - y, // M2: Rear-Right (CW)
            t + r - p + y, // M3: Rear-Left (CCW)
            t + r + p - y, // M4: Front-Left (CW)
        ];

        let mut out = [0u16; 4];
        for i in 0..4 {
            let norm = m[i].clamp(0.0, 1.0);
            out[i] = 48 + (norm * 1999.0) as u16;
        }
        out
    }
}
