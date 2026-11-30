//! Trapezoidal/triangular velocity profiling and 3D circular arc geometry (`MVR`).

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};

/// Normalized 1D trapezoidal (or short-stroke triangular) motion profile mapping virtual time
/// $\tau \in [0, T]$ onto path fraction $s(\tau) \in [0, 1]$ with $\dot{s}(0) = \dot{s}(T) = 0$.
///
/// Advancing $\tau$ by $\Delta \tau = \Delta t \cdot (\text{OVRD} / 100)$ allows live speed-override
/// adjustments mid-flight without position or phase discontinuities.
#[derive(Debug, Clone, Copy)]
pub struct TrapezoidalProfile {
    pub distance: f64,
    pub v_peak: f64,
    pub accel: f64,
    pub decel: f64,
    pub t_accel: f64,
    pub t_cruise: f64,
    pub t_decel: f64,
    pub d_accel: f64,
    pub d_cruise: f64,
    pub total_time: f64,
}

#[derive(Debug, Clone, Copy)]
pub struct ProfileSample {
    /// Normalized path progress in `[0.0, 1.0]`.
    pub s: f64,
    /// Instantaneous speed $dx/d\tau$ along `distance` (before multiplying by `ovrd_scale`).
    pub speed: f64,
    pub finished: bool,
}

impl TrapezoidalProfile {
    /// Constructs a smooth rest-to-rest profile over `distance` with nominal cruise speed `v_cruise`,
    /// acceleration `accel`, and deceleration `decel`. Automatically degrades to a symmetric/asymmetric
    /// triangle profile when `distance` is too short to reach `v_cruise`.
    pub fn new(distance: f64, v_cruise: f64, accel: f64, decel: f64) -> Self {
        let dist = distance.max(0.0);
        if dist < 1e-9 {
            return Self {
                distance: 0.0,
                v_peak: 0.0,
                accel: accel.max(1e-3),
                decel: decel.max(1e-3),
                t_accel: 0.0,
                t_cruise: 0.0,
                t_decel: 0.0,
                d_accel: 0.0,
                d_cruise: 0.0,
                total_time: 0.0,
            };
        }

        let v_nom = v_cruise.max(1e-4);
        let a = accel.max(1e-3);
        let d = decel.max(1e-3);

        let d_a_full = 0.5 * v_nom * v_nom / a;
        let d_d_full = 0.5 * v_nom * v_nom / d;

        if d_a_full + d_d_full <= dist {
            let d_c = dist - (d_a_full + d_d_full);
            let t_a = v_nom / a;
            let t_c = d_c / v_nom;
            let t_d = v_nom / d;
            Self {
                distance: dist,
                v_peak: v_nom,
                accel: a,
                decel: d,
                t_accel: t_a,
                t_cruise: t_c,
                t_decel: t_d,
                d_accel: d_a_full,
                d_cruise: d_c,
                total_time: t_a + t_c + t_d,
            }
        } else {
            let v_peak = (2.0 * dist * a * d / (a + d)).sqrt();
            let t_a = v_peak / a;
            let t_d = v_peak / d;
            let d_a = 0.5 * a * t_a * t_a;
            Self {
                distance: dist,
                v_peak,
                accel: a,
                decel: d,
                t_accel: t_a,
                t_cruise: 0.0,
                t_decel: t_d,
                d_accel: d_a,
                d_cruise: 0.0,
                total_time: t_a + t_d,
            }
        }
    }

    /// Evaluates normalized progress $s(\tau) \in [0, 1]$ and instantaneous speed at virtual time `tau`.
    pub fn sample(&self, tau: f64) -> ProfileSample {
        if self.total_time <= 1e-9 || self.distance <= 1e-9 {
            return ProfileSample {
                s: 1.0,
                speed: 0.0,
                finished: true,
            };
        }

        let t = tau.max(0.0);
        if t >= self.total_time {
            return ProfileSample {
                s: 1.0,
                speed: 0.0,
                finished: true,
            };
        }

        let (pos, speed) = if t < self.t_accel {
            (0.5 * self.accel * t * t, self.accel * t)
        } else if t < self.t_accel + self.t_cruise {
            let dt = t - self.t_accel;
            (self.d_accel + self.v_peak * dt, self.v_peak)
        } else {
            let rem = (self.total_time - t).max(0.0);
            (
                self.distance - 0.5 * self.decel * rem * rem,
                self.decel * rem,
            )
        };

        ProfileSample {
            s: (pos / self.distance).clamp(0.0, 1.0),
            speed,
            finished: false,
        }
    }
}

/// Shortest-arc quaternion spherical linear interpolation (`slerp`), flipping `q1` into `q0`'s
/// hemisphere when `q0 · q1 < 0` so orientation never spins $360^\circ - \theta$ the long way around.
pub fn slerp_shortest(
    q0: &UnitQuaternion<f64>,
    q1: &UnitQuaternion<f64>,
    s: f64,
) -> UnitQuaternion<f64> {
    let aligned_q1 = if q0.coords.dot(&q1.coords) < 0.0 {
        UnitQuaternion::new_unchecked(-q1.into_inner())
    } else {
        *q1
    };
    q0.slerp(&aligned_q1, s.clamp(0.0, 1.0))
}

/// Exact 3D circular arc passing from `iso1` through transit pose `iso2` to end pose `iso3` (`MVR`).
#[derive(Debug, Clone)]
pub struct CircularArc3d {
    pub center: Vector3<f64>,
    pub radius: f64,
    pub u_axis: Vector3<f64>,
    pub v_axis: Vector3<f64>,
    pub theta_mid: f64,
    pub theta_end: f64,
    pub arc_length_m: f64,
    pub q1: UnitQuaternion<f64>,
    pub q2: UnitQuaternion<f64>,
    pub q3: UnitQuaternion<f64>,
}

impl CircularArc3d {
    pub fn from_three_poses(
        iso1: &Isometry3<f64>,
        iso2: &Isometry3<f64>,
        iso3: &Isometry3<f64>,
    ) -> Result<Self, &'static str> {
        let p1 = iso1.translation.vector;
        let p2 = iso2.translation.vector;
        let p3 = iso3.translation.vector;

        let a = p2 - p1;
        let b = p3 - p1;
        let n = a.cross(&b);
        let n_sq = n.norm_squared();
        if n_sq < 1e-10 {
            return Err("MVR poses P1, P2, P3 are collinear; use MVS for linear segments.");
        }

        let center = p1 + (b.norm_squared() * n.cross(&a) + a.norm_squared() * b.cross(&n)) / (2.0 * n_sq);
        let r_vec = p1 - center;
        let radius = r_vec.norm();
        if radius < 1e-6 {
            return Err("MVR circle radius is degenerate (< 1 µm).");
        }

        let u_axis = r_vec / radius;
        let w_axis = n / n_sq.sqrt();
        let mut v_axis = w_axis.cross(&u_axis);

        let angle_on_plane = |p: Vector3<f64>, v_ax: Vector3<f64>| -> f64 {
            let d = p - center;
            let ang = (d.dot(&v_ax)).atan2(d.dot(&u_axis));
            if ang < 0.0 {
                ang + std::f64::consts::TAU
            } else {
                ang
            }
        };

        let mut theta_mid = angle_on_plane(p2, v_axis);
        let mut theta_end = angle_on_plane(p3, v_axis);
        if theta_mid > theta_end {
            v_axis = -v_axis;
            theta_mid = angle_on_plane(p2, v_axis);
            theta_end = angle_on_plane(p3, v_axis);
        }

        let arc_length_m = radius * theta_end;

        Ok(Self {
            center,
            radius,
            u_axis,
            v_axis,
            theta_mid,
            theta_end,
            arc_length_m,
            q1: iso1.rotation,
            q2: iso2.rotation,
            q3: iso3.rotation,
        })
    }

    pub fn sample_pose(&self, s: f64) -> Isometry3<f64> {
        let s = s.clamp(0.0, 1.0);
        let theta = s * self.theta_end;
        let pos = self.center + self.radius * (theta.cos() * self.u_axis + theta.sin() * self.v_axis);

        let rot = if self.theta_mid > 1e-6 && theta <= self.theta_mid {
            slerp_shortest(&self.q1, &self.q2, theta / self.theta_mid)
        } else if (self.theta_end - self.theta_mid) > 1e-6 {
            slerp_shortest(
                &self.q2,
                &self.q3,
                (theta - self.theta_mid) / (self.theta_end - self.theta_mid),
            )
        } else {
            slerp_shortest(&self.q1, &self.q3, s)
        };

        Isometry3::from_parts(Translation3::from(pos), rot)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn trapezoidal_and_triangular_profiles_start_and_end_at_zero_velocity() {
        // Long distance -> full trapezoid
        let trap = TrapezoidalProfile::new(0.50, 0.25, 0.50, 0.50);
        assert!(trap.t_cruise > 0.0);
        let s0 = trap.sample(0.0);
        let smid = trap.sample(trap.t_accel + 0.5 * trap.t_cruise);
        let send = trap.sample(trap.total_time);
        assert!(s0.s.abs() < 1e-9 && s0.speed.abs() < 1e-9);
        assert!((smid.speed - 0.25).abs() < 1e-9);
        assert!((send.s - 1.0).abs() < 1e-9 && send.speed.abs() < 1e-9 && send.finished);

        // Short distance -> triangular profile (v_peak < v_cruise)
        let tri = TrapezoidalProfile::new(0.02, 0.50, 0.80, 0.80);
        assert_eq!(tri.t_cruise, 0.0);
        assert!(tri.v_peak < 0.50);
        assert!((tri.sample(tri.total_time * 0.5).s - 0.5).abs() < 1e-6);
        assert!(tri.sample(tri.total_time).finished);
    }

    #[test]
    fn circular_arc_interpolates_start_transit_and_end_poses_at_constant_radius() {
        let p1 = Isometry3::translation(0.4, -0.1, 0.3);
        let p2 = Isometry3::translation(0.5, 0.0, 0.3);
        let p3 = Isometry3::translation(0.4, 0.1, 0.3);

        let arc = CircularArc3d::from_three_poses(&p1, &p2, &p3).expect("valid semicircle");
        assert!((arc.radius - 0.1).abs() < 1e-7);

        let start = arc.sample_pose(0.0).translation.vector;
        let mid = arc.sample_pose(0.5).translation.vector;
        let end = arc.sample_pose(1.0).translation.vector;
        assert!((start - p1.translation.vector).norm() < 1e-7);
        assert!((mid - p2.translation.vector).norm() < 1e-7);
        assert!((end - p3.translation.vector).norm() < 1e-7);
    }
}
