//! Browser playground for robo-control.
//!
//! The crate compiles to a dependency-free `wasm32-unknown-unknown` module with
//! plain `extern "C"` exports, so the page in `web/www` loads it with
//! `WebAssembly.instantiate` and no bindgen step. Numbers cross the boundary
//! through one shared `f64` buffer ([`io_ptr`]): JavaScript writes inputs there
//! and reads the state each export leaves behind.
//!
//! Four interactive sandboxes run the library's real models and controllers in
//! real time:
//!
//! | Sandbox | Plant | Controllers |
//! |---|---|---|
//! | cart-pole | [`CartPole`] | energy swing-up + LQR, LQR only, manual |
//! | drone | [`Quadrotor2D`] | cascaded PID, tracking LQR, LTV-MPC |
//! | arm | [`PlanarArmDyn`] | PD, PD + gravity, computed torque |
//! | AMR | [`Unicycle`] | pure pursuit, Kanayama, LQR, LTV-MPC |

#![allow(clippy::needless_range_loop)]

use nalgebra::{DMatrix, DVector};
use robo_control::controllers::arm::{ArmController, ArmLaw};
use robo_control::controllers::cartpole::EnergySwingUp;
use robo_control::controllers::path_tracking::{Kanayama, PurePursuit, RefPath};
use robo_control::controllers::quadrotor::{flat_reference, CascadedPid};
use robo_control::lqr::TrackingLqr;
use robo_control::model::{step, v, wrap, Dynamics};
use robo_control::models::{CartPole, PlanarArmDyn, Quadrotor2D, Unicycle};
use robo_control::mpc::LtvMpc;
use robo_control::robo_planning::trajectory::{
    densify, sample_traj, spline_path, time_parameterize, JointTrajectory, SpeedLimits, TrajPoint,
};
use robo_control::robo_planning::Vec2;
use std::cell::RefCell;

/// Length of the shared exchange buffer.
pub const IO_LEN: usize = 8192;
/// Independent copies of each sandbox, so two controllers can run side by side
/// under identical inputs. Every export takes the copy's index first.
pub const SLOTS: usize = 2;
/// Longest frame the simulators integrate in one call [s] (keeps tab switches calm).
const MAX_FRAME_S: f64 = 1.0 / 20.0;

thread_local! {
    static IO: RefCell<Vec<f64>> = RefCell::new(vec![0.0; IO_LEN]);
    static CP: RefCell<Vec<CartPoleSim>> = RefCell::new((0..SLOTS).map(|_| CartPoleSim::new(0)).collect());
    static DR: RefCell<Vec<DroneSim>> = RefCell::new((0..SLOTS).map(|_| DroneSim::new()).collect());
    static ARM: RefCell<Vec<ArmSim>> = RefCell::new((0..SLOTS).map(|_| ArmSim::new()).collect());
    static AMR: RefCell<Vec<AmrSim>> = RefCell::new((0..SLOTS).map(|_| AmrSim::new()).collect());
}

/// Runs `f` on copy `slot` (clamped to the last copy) of a sandbox.
fn with_slot<T: 'static, R>(
    key: &'static std::thread::LocalKey<RefCell<Vec<T>>>,
    slot: u32,
    f: impl FnOnce(&mut T) -> R,
) -> R {
    key.with(|v| {
        let mut v = v.borrow_mut();
        let i = (slot as usize).min(v.len() - 1);
        f(&mut v[i])
    })
}

fn write_io(vals: &[f64]) {
    IO.with(|io| {
        let mut io = io.borrow_mut();
        let n = vals.len().min(IO_LEN);
        io[..n].copy_from_slice(&vals[..n]);
    });
}

fn read_io(n: usize) -> Vec<f64> {
    IO.with(|io| io.borrow()[..n.min(IO_LEN)].to_vec())
}

/// Address of the shared `f64` buffer ([`IO_LEN`] values) in linear memory.
#[no_mangle]
pub extern "C" fn io_ptr() -> *mut f64 {
    IO.with(|io| io.borrow_mut().as_mut_ptr())
}

/// Number of whole `dt` steps in a frame of `frame_s` seconds, carrying the remainder.
fn substeps(acc: &mut f64, frame_s: f64, dt: f64) -> usize {
    *acc += frame_s.clamp(0.0, MAX_FRAME_S);
    let n = (*acc / dt).floor();
    *acc -= n * dt;
    n as usize
}

// ---------------------------------------------------------------- cart-pole

/// Cart-pole with a swing-up/LQR controller, an LQR-only controller and manual force.
pub struct CartPoleSim {
    model: CartPole,
    ctrl: EnergySwingUp,
    x: DVector<f64>,
    u: f64,
    t: f64,
    acc: f64,
    balanced_s: f64,
    /// time at which the pole had first stayed upright for a second [s] (NaN until then)
    upright_at: f64,
    u_sq: f64,
}

/// Half length of the cart track [m].
pub const CP_TRACK_M: f64 = 2.4;
const CP_DT: f64 = 0.01;

impl CartPoleSim {
    /// `start`: 0 hanging down, 1 upright with a small tilt.
    pub fn new(start: u32) -> Self {
        let model = CartPole::default();
        let theta = if start == 0 { std::f64::consts::PI } else { 0.15 };
        Self {
            ctrl: EnergySwingUp::new(model, CP_DT),
            model,
            x: v(&[0.0, 0.0, theta, 0.0]),
            u: 0.0,
            t: 0.0,
            acc: 0.0,
            balanced_s: 0.0,
            upright_at: f64::NAN,
            u_sq: 0.0,
        }
    }

    /// Advances by `frame_s`. `mode`: 0 swing-up + LQR, 1 LQR only, 2 manual.
    /// `push_n` is a hand force on the cart (or the whole command in manual mode).
    pub fn advance(&mut self, mode: u32, push_n: f64, frame_s: f64) {
        for _ in 0..substeps(&mut self.acc, frame_s, CP_DT) {
            let u_ctrl = match mode {
                0 => self.ctrl.control(&self.x)[0],
                1 => {
                    let mut e = self.x.clone();
                    e[2] = wrap(e[2]);
                    (-&self.ctrl.k_lqr * e)[0].clamp(-self.model.force_max_n, self.model.force_max_n)
                }
                _ => 0.0,
            };
            self.u = u_ctrl;
            // The hand force acts on top of the actuator, so it is not clipped by its limit.
            let mut xn = step(&self.model, &self.x, &v(&[u_ctrl]), CP_DT);
            let m = self.model.cart_mass_kg + self.model.pole_mass_kg;
            xn[1] += push_n / m * CP_DT;
            if xn[0].abs() > CP_TRACK_M {
                // Inelastic end stop.
                xn[0] = xn[0].clamp(-CP_TRACK_M, CP_TRACK_M);
                xn[1] = 0.0;
            }
            self.x = xn;
            self.t += CP_DT;
            self.u_sq += u_ctrl * u_ctrl * CP_DT;
            if wrap(self.x[2]).abs() < 0.2 {
                self.balanced_s += CP_DT;
                if self.balanced_s >= 1.0 && self.upright_at.is_nan() {
                    self.upright_at = self.t - self.balanced_s;
                }
            } else {
                self.balanced_s = 0.0;
            }
        }
    }

    fn publish(&self) {
        let bal = if self.ctrl.balancing(&self.x) { 1.0 } else { 0.0 };
        write_io(&[
            self.x[0],
            self.x[1],
            wrap(self.x[2]),
            self.x[3],
            self.u,
            bal,
            self.t,
            self.balanced_s,
            self.model.pole_length_m,
            self.model.energy(&self.x),
            self.upright_at,
            (self.u_sq / self.t.max(1e-9)).sqrt(),
        ]);
    }
}

/// Resets the cart-pole (`start`: 0 hanging, 1 near upright).
#[no_mangle]
pub extern "C" fn cp_reset(slot: u32, start: u32) {
    with_slot(&CP, slot, |s| {
        *s = CartPoleSim::new(start);
        s.publish();
    });
}

/// Adds `dthd` [rad/s] to the pole's angular velocity.
#[no_mangle]
pub extern "C" fn cp_kick(slot: u32, dthd: f64) {
    with_slot(&CP, slot, |s| s.x[3] += dthd);
}

/// Steps the cart-pole and writes
/// `[p, p_dot, theta, theta_dot, u, balancing, t, upright_s, pole_len, energy, upright_at, rms_u]`.
#[no_mangle]
pub extern "C" fn cp_step(slot: u32, mode: u32, push_n: f64, frame_s: f64) {
    with_slot(&CP, slot, |s| {
        s.advance(mode, push_n, frame_s);
        s.publish();
    });
}

// ---------------------------------------------------------------- drone

/// Smooth reference that chases a clicked target (critically damped, rate-limited).
#[derive(Clone, Copy)]
struct Chaser {
    p: [f64; 2],
    vel: [f64; 2],
    acc: [f64; 2],
}

impl Chaser {
    const WN: f64 = 2.2;
    const V_MAX: f64 = 2.5;
    const A_MAX: f64 = 4.0;

    fn step(&mut self, target: [f64; 2], dt: f64) {
        let mut a = [0.0; 2];
        for i in 0..2 {
            a[i] = Self::WN * Self::WN * (target[i] - self.p[i]) - 2.0 * Self::WN * self.vel[i];
        }
        let an = a[0].hypot(a[1]);
        if an > Self::A_MAX {
            a = [a[0] * Self::A_MAX / an, a[1] * Self::A_MAX / an];
        }
        for i in 0..2 {
            self.vel[i] += a[i] * dt;
        }
        let vn = self.vel[0].hypot(self.vel[1]);
        if vn > Self::V_MAX {
            self.vel = [self.vel[0] * Self::V_MAX / vn, self.vel[1] * Self::V_MAX / vn];
        }
        for i in 0..2 {
            self.p[i] += self.vel[i] * dt;
        }
        self.acc = a;
    }
}

/// Planar quadrotor chasing a target under adjustable wind.
pub struct DroneSim {
    q: Quadrotor2D,
    x: DVector<f64>,
    u: DVector<f64>,
    target: [f64; 2],
    chaser: Chaser,
    pid: CascadedPid,
    lqr: TrackingLqr,
    mpc: LtvMpc,
    mpc_hold: f64,
    last_mode: u32,
    t: f64,
    acc: f64,
    gust: [f64; 2],
    crashed: bool,
    err_sq: f64,
    err_max: f64,
    thrust_int: f64,
}

/// Drone world width and height [m].
pub const DR_WORLD: [f64; 2] = [12.0, 7.0];
const DR_DT: f64 = 0.01;
const DR_DT_MPC: f64 = 0.05;

impl DroneSim {
    /// Hovering at the left of the world.
    pub fn new() -> Self {
        let q = Quadrotor2D::default();
        let start = [2.0, 2.0];
        let mut mpc = LtvMpc::new(
            DMatrix::from_diagonal(&v(&[20.0, 20.0, 1.0, 2.0, 2.0, 0.1])),
            DMatrix::from_diagonal(&v(&[0.02, 0.02])),
            DMatrix::from_diagonal(&v(&[60.0, 60.0, 2.0, 5.0, 5.0, 0.2])),
            20,
            DR_DT_MPC,
        );
        mpc.iterations = 120;
        Self {
            q,
            x: v(&[start[0], start[1], 0.0, 0.0, 0.0, 0.0]),
            u: v(&[q.hover_thrust_n(), q.hover_thrust_n()]),
            target: start,
            chaser: Chaser {
                p: start,
                vel: [0.0; 2],
                acc: [0.0; 2],
            },
            pid: CascadedPid::new(q),
            lqr: TrackingLqr {
                q: DMatrix::from_diagonal(&v(&[20.0, 20.0, 1.0, 2.0, 2.0, 0.1])),
                r: DMatrix::from_diagonal(&v(&[0.05, 0.05])),
                horizon: 120,
                dt_s: DR_DT,
            },
            mpc,
            mpc_hold: 0.0,
            last_mode: u32::MAX,
            t: 0.0,
            acc: 0.0,
            gust: [0.0; 2],
            crashed: false,
            err_sq: 0.0,
            err_max: 0.0,
            thrust_int: 0.0,
        }
    }

    /// Sets the target position [m], kept inside the world.
    pub fn set_target(&mut self, x: f64, z: f64) {
        self.target = [x.clamp(0.3, DR_WORLD[0] - 0.3), z.clamp(0.3, DR_WORLD[1] - 0.3)];
    }

    /// Advances by `frame_s`. `mode`: 0 cascaded PID, 1 LQR, 2 LTV-MPC; `wind_n` is a steady side force.
    pub fn advance(&mut self, mode: u32, wind_n: f64, frame_s: f64) {
        if mode != self.last_mode {
            self.pid = CascadedPid::new(self.q);
            self.mpc_hold = 0.0;
            self.last_mode = mode;
        }
        for _ in 0..substeps(&mut self.acc, frame_s, DR_DT) {
            if self.crashed {
                break;
            }
            self.chaser.step(self.target, DR_DT);
            let c = self.chaser;
            self.u = match mode {
                0 => self.pid.control(&self.x, c.p, c.vel, c.acc, DR_DT),
                1 => {
                    let (xr, ur) = flat_reference(&self.q, c.p, c.vel, c.acc);
                    self.lqr.control(&self.q, &self.x, &xr, &ur)
                }
                _ => {
                    self.mpc_hold -= DR_DT;
                    if self.mpc_hold <= 1e-9 {
                        // Predict the chaser forward for the horizon.
                        let mut ch = c;
                        let mut refs = Vec::with_capacity(self.mpc.horizon + 1);
                        for k in 0..=self.mpc.horizon {
                            if k > 0 {
                                for _ in 0..5 {
                                    ch.step(self.target, DR_DT_MPC / 5.0);
                                }
                            }
                            refs.push(flat_reference(&self.q, ch.p, ch.vel, ch.acc));
                        }
                        self.mpc_hold = DR_DT_MPC;
                        self.mpc.control(&self.q, &self.x, &refs)
                    } else {
                        self.u.clone()
                    }
                }
            };
            self.u = self.q.clamp_input(&self.u);
            let mut f = [wind_n + self.gust[0], self.gust[1]];
            // Gusts decay over about half a second.
            self.gust = [self.gust[0] * (1.0 - 2.0 * DR_DT), self.gust[1] * (1.0 - 2.0 * DR_DT)];
            if self.x[1] < 0.4 {
                f[0] *= 0.5; // ground shelter
            }
            let mut xn = step(&self.q, &self.x, &self.u, DR_DT);
            xn[3] += f[0] / self.q.mass_kg * DR_DT;
            xn[4] += f[1] / self.q.mass_kg * DR_DT;
            if xn[1] < 0.1 {
                // Hard landing or a crash into the floor.
                if xn[4] < -3.0 || wrap(xn[2]).abs() > 1.0 {
                    self.crashed = true;
                }
                xn[1] = 0.1;
                xn[4] = xn[4].max(0.0);
                xn[3] *= 0.9;
            }
            xn[0] = xn[0].clamp(-1.0, DR_WORLD[0] + 1.0);
            xn[1] = xn[1].min(DR_WORLD[1] + 1.0);
            self.x = xn;
            self.t += DR_DT;
            let e = (self.x[0] - self.chaser.p[0]).hypot(self.x[1] - self.chaser.p[1]);
            self.err_sq += e * e * DR_DT;
            self.err_max = self.err_max.max(e);
            self.thrust_int += (self.u[0] + self.u[1]) * DR_DT;
        }
    }

    fn publish(&self, mode: u32) {
        let mut out = vec![
            self.x[0],
            self.x[1],
            self.x[2],
            self.x[3],
            self.x[4],
            self.x[5],
            self.u[0],
            self.u[1],
            self.chaser.p[0],
            self.chaser.p[1],
            self.target[0],
            self.target[1],
            self.t,
            if self.crashed { 1.0 } else { 0.0 },
            self.gust[0],
            (self.err_sq / self.t.max(1e-9)).sqrt(),
            self.err_max,
            self.thrust_int,
        ];
        let pred: Vec<f64> = if mode == 2 {
            self.mpc.predicted.iter().flat_map(|p| [p[0], p[1]]).collect()
        } else {
            vec![]
        };
        out.push((pred.len() / 2) as f64);
        out.extend(pred);
        write_io(&out);
    }
}

impl Default for DroneSim {
    fn default() -> Self {
        Self::new()
    }
}

/// Resets the drone to a hover.
#[no_mangle]
pub extern "C" fn dr_reset(slot: u32) {
    with_slot(&DR, slot, |s| {
        *s = DroneSim::new();
        s.publish(0);
    });
}

/// Sets the target position [m].
#[no_mangle]
pub extern "C" fn dr_target(slot: u32, x: f64, z: f64) {
    with_slot(&DR, slot, |s| s.set_target(x, z));
}

/// Hits the drone with a decaying gust force [N].
#[no_mangle]
pub extern "C" fn dr_gust(slot: u32, fx: f64, fz: f64) {
    with_slot(&DR, slot, |s| s.gust = [fx, fz]);
}

/// Steps the drone and writes
/// `[x, z, theta, vx, vz, theta_dot, f_l, f_r, ref_x, ref_z, target_x, target_z, t, crashed, gust,
/// rms_err, max_err, thrust_impulse, n_pred, pred..]`.
#[no_mangle]
pub extern "C" fn dr_step(slot: u32, mode: u32, wind_n: f64, frame_s: f64) {
    with_slot(&DR, slot, |s| {
        s.advance(mode, wind_n, frame_s);
        s.publish(mode);
    });
}

// ---------------------------------------------------------------- arm

/// Three-link arm reaching clicked targets with an unknown payload.
pub struct ArmSim {
    plant: PlanarArmDyn,
    nominal: PlanarArmDyn,
    x: DVector<f64>,
    tau: DVector<f64>,
    traj: Option<JointTrajectory>,
    traj_t: f64,
    goal_q: Vec<f64>,
    target: [f64; 2],
    reachable: bool,
    t: f64,
    acc: f64,
    /// tracking error since the last target: integral of squared error, duration, maximum
    err_sq: f64,
    err_t: f64,
    err_max: f64,
}

const ARM_DT: f64 = 0.002;

impl ArmSim {
    /// Arm at rest in an elbow-up pose.
    pub fn new() -> Self {
        let nominal = PlanarArmDyn::three_link();
        let q0 = [0.9, -1.2, -0.6];
        let ee = fk(&nominal.link_lengths_m, &q0);
        Self {
            plant: nominal.clone(),
            nominal,
            x: v(&[q0[0], q0[1], q0[2], 0.0, 0.0, 0.0]),
            tau: DVector::zeros(3),
            traj: None,
            traj_t: 0.0,
            goal_q: q0.to_vec(),
            target: [ee[3].x, ee[3].y],
            reachable: true,
            t: 0.0,
            acc: 0.0,
            err_sq: 0.0,
            err_t: 0.0,
            err_max: 0.0,
        }
    }

    fn q(&self) -> Vec<f64> {
        self.x.rows(0, 3).iter().copied().collect()
    }

    /// Plans a joint-space move to an end-effector target. Returns whether it is reachable.
    pub fn set_target(&mut self, x: f64, y: f64) -> bool {
        let l = self.nominal.link_lengths_m.clone();
        let start = self.goal_q.clone();
        let (q, err) = ik(&l, &start, [x, y]);
        self.target = [x, y];
        self.reachable = err < 0.02;
        // Re-plan from the current reference so the move stays smooth.
        let from = match &self.traj {
            Some(tr) => tr.sample(self.traj_t).0,
            None => self.q(),
        };
        self.goal_q = q.clone();
        self.traj = Some(JointTrajectory::new(vec![from, q], 1.5, 3.0));
        self.traj_t = 0.0;
        self.err_sq = 0.0;
        self.err_t = 0.0;
        self.err_max = 0.0;
        self.reachable
    }

    /// Advances by `frame_s`. `law`: 0 PD, 1 PD + gravity, 2 computed torque.
    pub fn advance(&mut self, law: u32, payload_kg: f64, frame_s: f64) {
        self.plant.payload_kg = payload_kg;
        let ctrl = ArmController {
            law: match law {
                0 => ArmLaw::Pd,
                1 => ArmLaw::PdGravity,
                _ => ArmLaw::ComputedTorque,
            },
            model: self.nominal.clone(),
            kp: vec![1500.0, 900.0, 300.0],
            kd: vec![150.0, 90.0, 25.0],
            wn_radps: 20.0,
        };
        for _ in 0..substeps(&mut self.acc, frame_s, ARM_DT) {
            let (qr, qdr, qddr) = match &self.traj {
                Some(tr) => tr.sample(self.traj_t),
                None => (self.goal_q.clone(), vec![0.0; 3], vec![0.0; 3]),
            };
            self.tau = self.plant.clamp_input(&ctrl.control(&self.x, &qr, &qdr, &qddr));
            self.x = step(&self.plant, &self.x, &self.tau, ARM_DT);
            self.traj_t += ARM_DT;
            self.t += ARM_DT;
            let l = &self.nominal.link_lengths_m;
            let e = fk(l, &self.q())[3].dist(fk(l, &qr)[3]);
            self.err_sq += e * e * ARM_DT;
            self.err_t += ARM_DT;
            self.err_max = self.err_max.max(e);
        }
    }

    fn publish(&self) {
        let q = self.q();
        let qr = match &self.traj {
            Some(tr) => tr.sample(self.traj_t).0,
            None => self.goal_q.clone(),
        };
        let ee = fk(&self.nominal.link_lengths_m, &q)[3];
        let eer = fk(&self.nominal.link_lengths_m, &qr)[3];
        write_io(&[
            q[0],
            q[1],
            q[2],
            self.tau[0],
            self.tau[1],
            self.tau[2],
            qr[0],
            qr[1],
            qr[2],
            ee.dist(eer),
            self.target[0],
            self.target[1],
            if self.reachable { 1.0 } else { 0.0 },
            self.t,
            self.plant.torque_max_nm[0],
            self.plant.torque_max_nm[1],
            self.plant.torque_max_nm[2],
            (self.err_sq / self.err_t.max(1e-9)).sqrt(),
            self.err_max,
            ee.dist(Vec2::new(self.target[0], self.target[1])),
        ]);
    }
}

impl Default for ArmSim {
    fn default() -> Self {
        Self::new()
    }
}

/// Joint positions of a planar arm with its base at the origin.
pub fn fk(l: &[f64], q: &[f64]) -> Vec<Vec2> {
    let mut pts = vec![Vec2::new(0.0, 0.0)];
    let (mut phi, mut p) = (0.0, Vec2::new(0.0, 0.0));
    for i in 0..l.len() {
        phi += q[i];
        p = Vec2::new(p.x + l[i] * phi.cos(), p.y + l[i] * phi.sin());
        pts.push(p);
    }
    pts
}

/// Damped least-squares IK from `q0`, keeping the joints near a relaxed pose.
/// Returns the solution and its end-effector error [m].
pub fn ik(l: &[f64], q0: &[f64], target: [f64; 2]) -> (Vec<f64>, f64) {
    let n = l.len();
    let mut q = q0.to_vec();
    let err = |q: &[f64]| {
        let e = fk(l, q)[n];
        [target[0] - e.x, target[1] - e.y]
    };
    for _ in 0..200 {
        let e = err(&q);
        if e[0].hypot(e[1]) < 1e-4 {
            break;
        }
        // Jacobian columns: z x (p_end - p_i).
        let pts = fk(l, &q);
        let mut j = DMatrix::zeros(2, n);
        for i in 0..n {
            j[(0, i)] = -(pts[n].y - pts[i].y);
            j[(1, i)] = pts[n].x - pts[i].x;
        }
        let lambda = 0.05;
        let jjt = &j * j.transpose() + DMatrix::identity(2, 2) * lambda * lambda;
        let Some(inv) = jjt.try_inverse() else { break };
        let dq = j.transpose() * inv * DVector::from_vec(vec![e[0], e[1]]);
        for i in 0..n {
            q[i] += dq[i].clamp(-0.3, 0.3);
            if i > 0 {
                q[i] = wrap(q[i]);
            }
        }
    }
    let e = err(&q);
    (q, e[0].hypot(e[1]))
}

/// Resets the arm.
#[no_mangle]
pub extern "C" fn arm_reset(slot: u32) {
    with_slot(&ARM, slot, |s| {
        *s = ArmSim::new();
        s.publish();
    });
}

/// Sets an end-effector target [m]; returns 1 when it is reachable.
#[no_mangle]
pub extern "C" fn arm_target(slot: u32, x: f64, y: f64) -> u32 {
    with_slot(&ARM, slot, |s| s.set_target(x, y) as u32)
}

/// Steps the arm and writes
/// `[q1, q2, q3, tau1, tau2, tau3, qr1, qr2, qr3, ee_err, target_x, target_y, reachable, t, tau_max1..3,
/// rms_err, max_err, dist_to_target]`.
#[no_mangle]
pub extern "C" fn arm_step(slot: u32, law: u32, payload_kg: f64, frame_s: f64) {
    with_slot(&ARM, slot, |s| {
        s.advance(law, payload_kg, frame_s);
        s.publish();
    });
}

// ---------------------------------------------------------------- AMR

/// Differential-drive robot following a hand-drawn path.
pub struct AmrSim {
    m: Unicycle,
    x: DVector<f64>,
    u: DVector<f64>,
    reference: Vec<TrajPoint>,
    rp: Option<RefPath>,
    mpc: LtvMpc,
    mpc_hold: f64,
    path_t: f64,
    t: f64,
    acc: f64,
    cte: f64,
    cte_sq: f64,
    cte_n: f64,
    last_mode: u32,
    /// path time when the robot first came to rest at the goal [s] (NaN until then)
    finish_t: f64,
}

/// AMR world width and height [m].
pub const AMR_WORLD: [f64; 2] = [12.0, 8.0];
const AMR_DT: f64 = 0.02;
const AMR_DT_MPC: f64 = 0.1;

fn unicycle_ref(tp: &TrajPoint) -> (DVector<f64>, DVector<f64>) {
    let w = tp.v_mps * tp.p.curvature;
    (v(&[tp.p.x, tp.p.y, tp.p.yaw_rad, tp.v_mps, w]), v(&[tp.v_mps, w]))
}

impl AmrSim {
    /// Robot parked at the left of the floor.
    pub fn new() -> Self {
        Self {
            m: Unicycle::default(),
            x: v(&[1.5, 4.0, 0.0, 0.0, 0.0]),
            u: DVector::zeros(2),
            reference: vec![],
            rp: None,
            mpc: Self::new_mpc(),
            mpc_hold: 0.0,
            path_t: 0.0,
            t: 0.0,
            acc: 0.0,
            cte: 0.0,
            cte_sq: 0.0,
            cte_n: 0.0,
            last_mode: u32::MAX,
            finish_t: f64::NAN,
        }
    }

    fn new_mpc() -> LtvMpc {
        LtvMpc::new(
            DMatrix::from_diagonal(&v(&[10.0, 10.0, 4.0, 0.5, 0.2])),
            DMatrix::from_diagonal(&v(&[0.5, 0.2])),
            DMatrix::from_diagonal(&v(&[30.0, 30.0, 10.0, 1.0, 0.5])),
            15,
            AMR_DT_MPC,
        )
    }

    /// Replaces the path with a spline through `pts`, starting at the robot. Returns its sample count.
    pub fn set_path(&mut self, pts: &[[f64; 2]], v_max: f64) -> usize {
        let mut wps = vec![Vec2::new(self.x[0], self.x[1])];
        for p in pts {
            let q = Vec2::new(p[0], p[1]);
            if wps.last().unwrap().dist(q) > 0.25 {
                wps.push(q);
            }
        }
        if wps.len() < 2 {
            return 0;
        }
        let path = spline_path(&densify(&wps, 0.8), 0.05);
        self.reference = time_parameterize(
            &path,
            &SpeedLimits {
                v_max_mps: v_max.clamp(0.2, self.m.v_max_mps),
                a_max_mps2: 0.8,
                a_lat_max_mps2: 0.8,
            },
        );
        self.rp = Some(RefPath::new(self.reference.clone()));
        self.mpc = Self::new_mpc();
        self.mpc_hold = 0.0;
        self.path_t = 0.0;
        self.cte_sq = 0.0;
        self.cte_n = 0.0;
        self.finish_t = f64::NAN;
        self.reference.len()
    }

    /// Advances by `frame_s`. `mode`: 0 pure pursuit, 1 Kanayama, 2 LQR, 3 LTV-MPC.
    pub fn advance(&mut self, mode: u32, frame_s: f64) {
        if mode != self.last_mode {
            self.mpc = Self::new_mpc();
            self.mpc_hold = 0.0;
            self.last_mode = mode;
        }
        for _ in 0..substeps(&mut self.acc, frame_s, AMR_DT) {
            let x = self.x.clone();
            let cmd = match self.rp.as_mut() {
                None => v(&[0.0, 0.0]),
                Some(rp) => {
                    let r = &self.reference;
                    let t = self.path_t;
                    match mode {
                        0 => {
                            let pp = PurePursuit {
                                lookahead_min_m: 0.5,
                                lookahead_gain_s: 0.6,
                            };
                            let i = rp.nearest(x[0], x[1]);
                            let vel = rp.speed(i, 0.25, 0.4);
                            let k = pp.curvature(rp, i, x[0], x[1], x[2], vel);
                            v(&[vel, vel * k])
                        }
                        1 => {
                            let kan = Kanayama {
                                kx: 1.5,
                                ky: 6.0,
                                kth: 3.0,
                            };
                            let (vv, w) = kan.control(x[0], x[1], x[2], &sample_traj(r, t));
                            v(&[vv, w])
                        }
                        2 => {
                            let lqr = TrackingLqr {
                                q: DMatrix::from_diagonal(&v(&[10.0, 10.0, 4.0, 0.5, 0.2])),
                                r: DMatrix::from_diagonal(&v(&[1.0, 0.5])),
                                horizon: 60,
                                dt_s: AMR_DT,
                            };
                            let (xr, ur) = unicycle_ref(&sample_traj(r, t));
                            lqr.control(&self.m, &x, &xr, &ur)
                        }
                        _ => {
                            self.mpc_hold -= AMR_DT;
                            if self.mpc_hold <= 1e-9 {
                                self.mpc_hold = AMR_DT_MPC;
                                let refs: Vec<_> = (0..=self.mpc.horizon)
                                    .map(|k| unicycle_ref(&sample_traj(r, t + k as f64 * AMR_DT_MPC)))
                                    .collect();
                                self.mpc.control(&self.m, &x, &refs)
                            } else {
                                self.u.clone()
                            }
                        }
                    }
                }
            };
            self.u = self.m.clamp_input(&cmd);
            let mut xn = step(&self.m, &self.x, &self.u, AMR_DT);
            xn[0] = xn[0].clamp(0.2, AMR_WORLD[0] - 0.2);
            xn[1] = xn[1].clamp(0.2, AMR_WORLD[1] - 0.2);
            xn[2] = wrap(xn[2]);
            self.x = xn;
            self.t += AMR_DT;
            if !self.reference.is_empty() {
                self.path_t += AMR_DT;
                self.cte = self
                    .reference
                    .iter()
                    .map(|p| (p.p.x - self.x[0]).hypot(p.p.y - self.x[1]))
                    .fold(f64::INFINITY, f64::min);
                let t_end = self.reference.last().unwrap().t_s;
                if self.path_t <= t_end + 1.0 {
                    self.cte_sq += self.cte * self.cte;
                    self.cte_n += 1.0;
                }
                let end = self.reference.last().unwrap().p;
                let at_goal = (self.x[0] - end.x).hypot(self.x[1] - end.y) < 0.1 && self.x[3].abs() < 0.05;
                if self.finish_t.is_nan() && self.path_t > 0.5 && at_goal {
                    self.finish_t = self.path_t;
                }
            }
        }
    }

    fn publish(&self, mode: u32) {
        let (rx, ry, done) = if self.reference.is_empty() {
            (f64::NAN, f64::NAN, 0.0)
        } else {
            let p = sample_traj(&self.reference, self.path_t);
            let t_end = self.reference.last().unwrap().t_s;
            (p.p.x, p.p.y, if self.path_t > t_end { 1.0 } else { 0.0 })
        };
        let rms = if self.cte_n > 0.0 {
            (self.cte_sq / self.cte_n).sqrt()
        } else {
            0.0
        };
        let mut out = vec![
            self.x[0],
            self.x[1],
            self.x[2],
            self.x[3],
            self.x[4],
            rx,
            ry,
            self.cte,
            rms,
            done,
            self.t,
            self.finish_t,
        ];
        let pred: Vec<f64> = if mode == 3 && !self.reference.is_empty() {
            self.mpc.predicted.iter().flat_map(|p| [p[0], p[1]]).collect()
        } else {
            vec![]
        };
        out.push((pred.len() / 2) as f64);
        out.extend(pred);
        write_io(&out);
    }
}

impl Default for AmrSim {
    fn default() -> Self {
        Self::new()
    }
}

/// Resets the AMR and clears its path.
#[no_mangle]
pub extern "C" fn amr_reset(slot: u32) {
    with_slot(&AMR, slot, |s| {
        *s = AmrSim::new();
        s.publish(0);
    });
}

/// Reads `n` waypoints `(x, y)` from the buffer, builds a reference from the
/// robot's position through them, and writes the reference polyline
/// `[x0, y0, x1, y1, ..]` back (every few samples). Returns the number of points written.
#[no_mangle]
pub extern "C" fn amr_path(slot: u32, n: u32, v_max: f64) -> u32 {
    let raw = read_io(2 * n as usize);
    let pts: Vec<[f64; 2]> = raw.chunks(2).map(|c| [c[0], c[1]]).collect();
    with_slot(&AMR, slot, |s| {
        if s.set_path(&pts, v_max) == 0 {
            return 0;
        }
        let line: Vec<f64> = s
            .reference
            .iter()
            .step_by(2)
            .chain(s.reference.last())
            .flat_map(|p| [p.p.x, p.p.y])
            .take(IO_LEN)
            .collect();
        write_io(&line);
        (line.len() / 2) as u32
    })
}

/// Steps the AMR and writes
/// `[x, y, theta, v, w, ref_x, ref_y, cte, rms_cte, done, t, finish_t, n_pred, pred..]`.
#[no_mangle]
pub extern "C" fn amr_step(slot: u32, mode: u32, frame_s: f64) {
    with_slot(&AMR, slot, |s| {
        s.advance(mode, frame_s);
        s.publish(mode);
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn slots_run_independently_through_the_exports() {
        // Slot 0 uses energy swing-up, slot 1 saturated LQR; both see the same frames.
        for slot in 0..2 {
            cp_reset(slot, 0);
        }
        let mut last = [[0.0; 12]; 2];
        for _ in 0..(10.0 * 60.0) as usize {
            for slot in 0..2u32 {
                cp_step(slot, slot, 0.0, 1.0 / 60.0);
                last[slot as usize].copy_from_slice(&read_io(12));
            }
        }
        assert!(
            last[0][2].abs() < 0.1 && last[0][10].is_finite(),
            "swing-up: {:?}",
            last[0]
        );
        assert!(last[1][10].is_finite(), "LQR only: {:?}", last[1]);
        // Saturated LQR also gets up, but later and with more force.
        assert!(last[0][10] < last[1][10] && last[0][11] < last[1][11]);
        // Out-of-range slots fall back to the last copy instead of panicking.
        cp_kick(7, 1.0);
    }

    #[test]
    fn comparison_metrics_separate_the_controllers() {
        // Returns (rms tracking error, final distance to target) after 3 s.
        let run = |law: u32, payload: f64| {
            let mut s = ArmSim::new();
            s.set_target(1.2, -0.8);
            for _ in 0..(3.0 * 60.0) as usize {
                s.advance(law, payload, 1.0 / 60.0);
            }
            let ee = fk(&s.nominal.link_lengths_m, &s.q())[3];
            ((s.err_sq / s.err_t).sqrt(), ee.dist(Vec2::new(1.2, -0.8)))
        };
        // With the model right, computed torque tracks best; with an unknown
        // 3 kg payload its model-scaled gains leave the largest sag.
        assert!(run(2, 0.0).0 < run(1, 0.0).0 && run(1, 0.0).0 < run(0, 0.0).0);
        assert!(run(2, 3.0).1 > run(1, 3.0).1, "{:?} vs {:?}", run(2, 3.0), run(1, 3.0));

        let mut s = AmrSim::new();
        s.set_path(&[[5.0, 6.0], [9.0, 3.0]], 1.0);
        for _ in 0..(20.0 * 60.0) as usize {
            s.advance(0, 1.0 / 60.0);
        }
        assert!(s.finish_t.is_finite() && s.finish_t < 20.0, "finish {}", s.finish_t);
    }

    #[test]
    fn cartpole_swings_up_in_the_browser_loop() {
        let mut s = CartPoleSim::new(0);
        for _ in 0..(12.0 * 60.0) as usize {
            s.advance(0, 0.0, 1.0 / 60.0);
        }
        assert!(wrap(s.x[2]).abs() < 0.1, "theta {}", s.x[2]);
    }

    #[test]
    fn drone_reaches_target_with_each_controller() {
        for mode in 0..3 {
            let mut s = DroneSim::new();
            s.target = [9.0, 5.0];
            for _ in 0..(8.0 * 60.0) as usize {
                s.advance(mode, 1.0, 1.0 / 60.0);
            }
            let e = (s.x[0] - 9.0).hypot(s.x[1] - 5.0);
            assert!(!s.crashed && e < 0.3, "mode {mode}: err {e}");
        }
    }

    #[test]
    fn arm_reaches_target_with_computed_torque() {
        let mut s = ArmSim::new();
        assert!(s.set_target(1.2, -0.8));
        for _ in 0..(4.0 * 60.0) as usize {
            s.advance(2, 0.0, 1.0 / 60.0);
        }
        let ee = fk(&s.nominal.link_lengths_m, &s.q())[3];
        assert!((ee.x - 1.2).hypot(ee.y + 0.8) < 0.02);
        assert!(!s.set_target(5.0, 0.0), "outside the workspace");
    }

    #[test]
    fn amr_follows_a_drawn_path_with_each_controller() {
        for mode in 0..4 {
            let mut s = AmrSim::new();
            let n = s.set_path(&[[4.0, 6.0], [7.0, 2.0], [10.0, 4.0]], 1.2);
            assert!(n > 10);
            for _ in 0..(25.0 * 60.0) as usize {
                s.advance(mode, 1.0 / 60.0);
            }
            assert!((s.x[0] - 10.0).hypot(s.x[1] - 4.0) < 0.3, "mode {mode}: {:?}", s.x);
            assert!(s.cte_sq / s.cte_n < 0.2 * 0.2, "mode {mode}");
        }
    }
}
