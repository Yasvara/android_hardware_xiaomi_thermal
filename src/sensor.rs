// Copyright (C) 2026 IRedDragonICY
// SPDX-License-Identifier: GPL-2.0-only

//! Sensor reading with variable-dt Kalman filter and VIRTUAL-SENSOR0 computation.
//!
//! Optimizations:
//! - Lazy per-zone FD opening (opens only the ~9 active zones instead of all 74)
//! - Single-stage Kalman on fused VSENSOR0 (eliminates 7× redundant filters + double phase lag)
//! - Variable `dt_s` propagation (accurate dT/dt across 1s screen-on, 3s screen-off, and suspend)
//! - Unit-consistent mC² covariance matrices
//! - Deduplicated `battery` / `charger_therm` reads across VSENSOR0 and charging roles

use log::{info, warn};

use crate::io::SysfsFd;

// ---- VIRTUAL-SENSOR0 weights (RE'd from decrypt.txt) ----
// Sensors: battery, pa_therm0, pa_therm1, quiet_therm, charger_therm, wifi_therm, cpu_therm
// Positive sum = 1603, negative sum = -661, net sum = 942, compensation offset = 1034 mC.
const VSENSOR_SENSOR_NAMES: [&str; 7] = [
    "battery", "pa_therm0", "pa_therm1", "quiet_therm",
    "charger_therm", "wifi_therm", "cpu_therm",
];
const VSENSOR_WEIGHTS: [i64; 7] = [242, 424, -165, 715, -228, 222, -268];
const VSENSOR_COMPENSATION: i64 = 1034; // milli-°C offset

// ---- 120W fast-charging false-droop & transient inversion guards ----
// Xiaomi's OLS skin regression assigns negative weights to local hotspots
// (charger_therm=-228, cpu_therm=-268, pa_therm1=-165) calibrated at steady state.
// Under 120W fast charging (~20-22A), charger_therm spikes +20..35°C in 30-60s while
// the 6500 mAh pack and chassis lag behind, causing raw VSENSOR0 to falsely DROP
// by 4-7°C and then abruptly JUMP when heat soaks in or the charge pump throttles.
const VSENSOR_NEG_EXCESS_MAX_MC: i64 = 4_000;      // max +4.0°C hotspot subtraction at normal load
const VSENSOR_CHG_NEG_EXCESS_MAX_MC: i64 = 2_000;  // max +2.0°C charger_therm subtraction while fast-charging
const VSENSOR_CP_COUPLE_THRESH_MC: i64 = 8_000;    // start coupling CP heat into skin above chassis+8°C
const VSENSOR_CP_COUPLE_GAIN_PERMILLE: i64 = 80;   // 8% of excess CP heat above threshold
const VSENSOR_CP_COUPLE_MAX_MC: i64 = 3_000;       // cap CP-to-skin lead coupling at +3.0°C

/// Charging current threshold (µA) above which fast-charge false-droop guards engage.
pub(crate) const FAST_CHARGE_CURRENT_UA: i64 = 5_000_000; // 5 A (~22 W+)
/// High-power charging threshold (µA) where board-referred temp leads the slow cell NTC.
const HIGH_POWER_CHARGE_CURRENT_UA: i64 = 8_000_000; // 8 A (~35 W..120 W)
/// Max physically plausible cell cooling rate (mC/s) while >=5A is actively heating
/// the pack and board/charge-pump thermistors are hot or rising.
const FAST_CHARGE_MAX_COOL_RATE_MC_PER_S: f64 = 15.0; // -0.015 °C/s (-0.9 °C/min)
const DROOP_LOG_PERIOD: u32 = 15;

/// Compute raw VSENSOR0 skin temperature (mC) from the 7 constituent thermal zones.
///
/// Preserves exact stock OLS calibration at idle/steady state while preventing
/// non-minimum-phase temperature drops (false cooling) when `charger_therm` or
/// `cpu_therm` spikes rapidly during 120W fast charging or burst loads.
pub(crate) fn compute_vsensor0_raw(
    readings: &[Option<i64>; 7],
    fast_charging: bool,
) -> Option<i64> {
    let mut pos_sum: i64 = 0;
    let mut pos_w: i64 = 0;
    let mut valid_count = 0usize;

    for (i, &reading) in readings.iter().enumerate() {
        if let Some(raw_mc) = reading {
            valid_count += 1;
            if VSENSOR_WEIGHTS[i] > 0 {
                pos_sum += raw_mc * VSENSOR_WEIGHTS[i];
                pos_w += VSENSOR_WEIGHTS[i];
            }
        }
    }
    if valid_count < 3 || pos_w <= 0 {
        return None;
    }

    let t_pos = pos_sum / pos_w;

    let mut weighted_sum: i64 = 0;
    let mut active_weight_sum: i64 = 0;
    for (i, &reading) in readings.iter().enumerate() {
        let Some(raw_mc) = reading else { continue };
        let w = VSENSOR_WEIGHTS[i];
        let eff_mc = if w < 0 {
            let max_excess = if i == 4 && fast_charging {
                VSENSOR_CHG_NEG_EXCESS_MAX_MC
            } else {
                VSENSOR_NEG_EXCESS_MAX_MC
            };
            raw_mc.min(t_pos + max_excess)
        } else {
            raw_mc
        };
        weighted_sum += eff_mc * w;
        active_weight_sum += w;
    }

    if active_weight_sum <= 0 {
        return None;
    }

    let mut raw_vsensor = weighted_sum / active_weight_sum + VSENSOR_COMPENSATION;

    if fast_charging {
        if let Some(cp_mc) = readings[4] {
            let cp_excess = (cp_mc - (t_pos + VSENSOR_CP_COUPLE_THRESH_MC)).max(0);
            let cp_couple = ((cp_excess * VSENSOR_CP_COUPLE_GAIN_PERMILLE) / 1000)
                .min(VSENSOR_CP_COUPLE_MAX_MC);
            raw_vsensor += cp_couple;
        }
        if let Some(batt_mc) = readings[0] {
            raw_vsensor = raw_vsensor.max(batt_mc);
        }
    }

    Some(raw_vsensor)
}

/// Cross-validates `cell_temp` against `board_temp` (`batt_therm`) and `charger_therm`
/// during high-current fast charging (up to 120W / 22A) so transient NTC ground-bounce
/// droop or cell thermal lag cannot falsely report cooling and delay SIC throttling.
pub(crate) struct ChargeTempGuard {
    guarded_cell_mc: Option<i64>,
    prev_board_mc: Option<i64>,
    prev_pump_mc: Option<i64>,
}

impl ChargeTempGuard {
    pub(crate) fn new() -> Self {
        Self {
            guarded_cell_mc: None,
            prev_board_mc: None,
            prev_pump_mc: None,
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn fuse(
        &mut self,
        cell_mc: i64,
        board_mc: i64,
        pump_mc: i64,
        board_offset_mc: i64,
        w_cell: i64,
        w_board: i64,
        charge_current_ua: i64,
        dt_s: f64,
    ) -> (i64, i64, bool) {
        let fast_charging = charge_current_ua >= FAST_CHARGE_CURRENT_UA;
        let high_power = charge_current_ua >= HIGH_POWER_CHARGE_CURRENT_UA;
        let board_rising = self.prev_board_mc.is_some_and(|p| board_mc > p);
        let pump_rising = self.prev_pump_mc.is_some_and(|p| pump_mc > p);
        let board_or_pump_hot = pump_mc >= cell_mc + 5_000
            || board_mc >= cell_mc + 3_000
            || board_rising
            || pump_rising;

        let mut droop_detected = false;
        let effective_cell = match self.guarded_cell_mc {
            Some(prev) if fast_charging && board_or_pump_hot && cell_mc < prev => {
                let dt = if dt_s.is_finite() { dt_s.clamp(0.1, 10.0) } else { 1.0 };
                let max_drop = (FAST_CHARGE_MAX_COOL_RATE_MC_PER_S * dt).round() as i64;
                let floor = prev - max_drop.max(1);
                if cell_mc < floor {
                    droop_detected = true;
                    floor
                } else {
                    cell_mc
                }
            }
            _ => cell_mc,
        };

        self.guarded_cell_mc = Some(effective_cell);
        self.prev_board_mc = Some(board_mc);
        self.prev_pump_mc = Some(pump_mc);

        let board_referred = board_mc - board_offset_mc;
        let board_term = if fast_charging {
            board_referred.max(effective_cell)
        } else {
            board_referred
        };

        let wdiv = w_cell + w_board;
        let mut charge_temp = if wdiv > 0 {
            (effective_cell * w_cell + board_term * w_board) / wdiv
        } else {
            effective_cell
        };

        if high_power && board_referred > effective_cell {
            // Under 35-120W charging, board thermistor heats 1-3 min before the
            // 6500 mAh cell core catches up. Lift charge_temp smoothly toward
            // board_referred (and full board_referred if cell NTC is actively drooping).
            let lead_floor = if droop_detected {
                board_referred
            } else {
                (effective_cell + board_referred) / 2
            };
            charge_temp = charge_temp.max(lead_floor);
        }

        (charge_temp, effective_cell, droop_detected)
    }
}

const CELL_NAME_FALLBACK: &str = "battery";
const BOARD_NAME_FALLBACK: &str = "batt_therm";
const PUMP_NAME_FALLBACK: &str = "charger_therm";

const BATTERY_CURRENT_PATH: &str = "/sys/class/power_supply/battery/current_now";
const BATTERY_VOLTAGE_PATH: &str = "/sys/class/power_supply/battery/voltage_now";

// ---- Kalman Filter tuning (all variances in milli-°C² to match state units!) ----
// 0.5 °C² = 500_000 mC²; 0.1 (°C/s)² = 100_000 (mC/s)²; 2.0 °C² = 2_000_000 mC²
const KALMAN_Q_TEMP: f64 = 500_000.0;
const KALMAN_Q_RATE: f64 = 100_000.0;
const KALMAN_R: f64 = 2_000_000.0;
const KALMAN_P00_INIT: f64 = 10_000_000.0; // ~3.16 °C initial std dev
const KALMAN_P11_INIT: f64 = 1_000_000.0;  // ~1.0 °C/s initial rate std dev

/// 2-state Kalman filter `[temperature (mC), dT/dt (mC/s)]` supporting variable `dt_s`.
pub struct KalmanFilter {
    x_temp: f64,
    x_rate: f64,
    p00: f64,
    p01: f64,
    p11: f64,
    initialized: bool,
}

impl KalmanFilter {
    pub fn new() -> Self {
        KalmanFilter {
            x_temp: 0.0,
            x_rate: 0.0,
            p00: KALMAN_P00_INIT,
            p01: 0.0,
            p11: KALMAN_P11_INIT,
            initialized: false,
        }
    }

    /// Update at nominal 1 Hz (kept for unit tests and fixed-cadence callers).
    #[allow(dead_code)]
    pub fn update(&mut self, measurement_mc: i64) -> i64 {
        self.update_dt(measurement_mc, 1.0)
    }

    /// Update with actual elapsed interval `dt_s` (seconds), clamped to `[0.1, 10.0]`
    /// so suspend gaps or 3 s screen-off polling keep `x_rate` in true `mC/s`.
    pub fn update_dt(&mut self, measurement_mc: i64, dt_s: f64) -> i64 {
        let z = measurement_mc as f64;

        if !self.initialized {
            self.x_temp = z;
            self.x_rate = 0.0;
            self.initialized = true;
            return measurement_mc;
        }

        let dt = if dt_s.is_finite() { dt_s.clamp(0.1, 10.0) } else { 1.0 };

        // If the device just resumed from a long suspend (> 8s gap), reset rate
        // rather than extrapolating stale slope across minutes of sleep.
        if dt_s > 8.0 {
            self.x_temp = z;
            self.x_rate = 0.0;
            self.p00 = KALMAN_P00_INIT;
            self.p01 = 0.0;
            self.p11 = KALMAN_P11_INIT;
            return measurement_mc;
        }

        // ---- Predict step ----
        let x_pred_temp = self.x_temp + self.x_rate * dt;
        let x_pred_rate = self.x_rate;

        let p00_pred = self.p00 + dt * (self.p01 + self.p01)
            + dt * dt * self.p11
            + KALMAN_Q_TEMP * dt;
        let p01_pred = self.p01 + dt * self.p11 + KALMAN_Q_RATE * 0.5 * dt;
        let p11_pred = self.p11 + KALMAN_Q_RATE * dt;

        // ---- Update step ----
        let y = z - x_pred_temp;
        let s = p00_pred + KALMAN_R;
        let s_inv = 1.0 / s;

        let k0 = p00_pred * s_inv;
        let k1 = p01_pred * s_inv;

        self.x_temp = x_pred_temp + k0 * y;
        self.x_rate = x_pred_rate + k1 * y;

        self.p00 = (1.0 - k0) * p00_pred;
        self.p01 = (1.0 - k0) * p01_pred;
        self.p11 = (-k1 * p01_pred + p11_pred).max(0.0);

        self.x_temp as i64
    }

    /// Estimated rate of temperature change (`mC/s`).
    pub fn rate(&self) -> f64 {
        self.x_rate
    }

    /// Predict temperature `seconds_ahead` into the future (`mC`).
    pub fn predict(&self, seconds_ahead: f64) -> i64 {
        (self.x_temp + self.x_rate * seconds_ahead) as i64
    }
}

struct ZoneEntry {
    name: String,
    path: String,
    fd: Option<SysfsFd>,
}

impl ZoneEntry {
    fn open_if_needed(&mut self) {
        if self.fd.is_none() {
            self.fd = SysfsFd::open_ro_owned(self.path.clone());
        }
    }

    fn read_int(&self) -> Option<i64> {
        self.fd.as_ref().and_then(|f| f.read_int())
    }
}

/// Sensor pool: lazy-opened fds for active thermal zones + VSENSOR0 & charging fusion.
pub struct SensorPool {
    vsensor_indices: [i32; 7],
    pub vsensor_fused_filter: KalmanFilter,

    zones: Vec<ZoneEntry>,

    pub vsensor0: i64,
    battery_zone_idx: i32,
    pub battery_temp: i64,

    // ---- Charging protection sensors (by role) ----
    pub cell_temp: i64,
    pub board_temp: i64,
    pub charger_therm: i64,
    pub charge_temp: i64,
    cell_idx: i32,
    board_idx: i32,
    chg_therm_idx: i32,

    // Cached active sensor role names to avoid re-scanning zones every cycle.
    cell_name: String,
    board_name: String,
    pump_name: String,
    board_offset_mc: i64,
    w_cell: i64,
    w_board: i64,

    // ---- Battery power telemetry ----
    current_now_fd: Option<SysfsFd>,
    voltage_now_fd: Option<SysfsFd>,
    pub battery_current_ua: i64,
    pub battery_voltage_uv: i64,

    // ---- Fast-charge false-droop guard ----
    charge_temp_guard: ChargeTempGuard,
    droop_log_counter: u32,
}

impl SensorPool {
    /// Initialize sensor pool from discovered `(type_name, temp_path)` pairs.
    /// Only opens `/temp` FDs for zones actually bound to VSENSOR0 or charging roles.
    pub fn new(discovered: Vec<(String, String)>) -> Self {
        let mut zones: Vec<ZoneEntry> = discovered
            .into_iter()
            .map(|(name, path)| ZoneEntry { name, path, fd: None })
            .collect();

        let mut vsensor_indices = [-1i32; 7];
        let mut battery_zone_idx: i32 = -1;

        for (i, name) in VSENSOR_SENSOR_NAMES.iter().enumerate() {
            if let Some(j) = zones.iter().position(|z| z.name == *name) {
                vsensor_indices[i] = j as i32;
                zones[j].open_if_needed();
                if *name == "battery" {
                    battery_zone_idx = j as i32;
                }
            } else {
                warn!("VSENSOR0 sensor '{}' not found in thermal zones!", name);
            }
        }

        let bind_role = |zones: &mut [ZoneEntry], role_name: &str| -> i32 {
            if let Some(j) = zones.iter().position(|z| z.name == role_name) {
                zones[j].open_if_needed();
                j as i32
            } else {
                -1
            }
        };

        let cell_idx = bind_role(&mut zones, CELL_NAME_FALLBACK);
        let board_idx = bind_role(&mut zones, BOARD_NAME_FALLBACK);
        let chg_therm_idx = bind_role(&mut zones, PUMP_NAME_FALLBACK);

        if cell_idx < 0 {
            warn!("cell sensor missing — cell protection degraded");
        }
        if chg_therm_idx < 0 {
            warn!("charger_therm missing — charge pump governor degraded");
        }

        let open_count = zones.iter().filter(|z| z.fd.is_some()).count();
        info!(
            "Discovered {} thermal zones, opened {} active fds (VSENSOR0 + charging)",
            zones.len(),
            open_count
        );

        SensorPool {
            vsensor_indices,
            vsensor_fused_filter: KalmanFilter::new(),
            zones,
            vsensor0: 25_000,
            battery_zone_idx,
            battery_temp: 30_000,
            cell_temp: 30_000,
            board_temp: 30_000,
            charger_therm: 30_000,
            charge_temp: 30_000,
            cell_idx,
            board_idx,
            chg_therm_idx,
            cell_name: CELL_NAME_FALLBACK.to_string(),
            board_name: BOARD_NAME_FALLBACK.to_string(),
            pump_name: PUMP_NAME_FALLBACK.to_string(),
            board_offset_mc: 6_000,
            w_cell: 800,
            w_board: 200,
            current_now_fd: SysfsFd::open_ro(BATTERY_CURRENT_PATH),
            voltage_now_fd: SysfsFd::open_ro(BATTERY_VOLTAGE_PATH),
            battery_current_ua: 0,
            battery_voltage_uv: 0,
            charge_temp_guard: ChargeTempGuard::new(),
            droop_log_counter: 0,
        }
    }

    /// Read all active sensors at 1 Hz nominal cadence (startup convenience).
    pub fn poll(&mut self) {
        self.poll_dt(1.0);
    }

    /// Read all active sensors and advance Kalman filters with true elapsed `dt_s`.
    /// ZERO heap allocation; deduplicates `battery` and `charger_therm` reads.
    pub fn poll_dt(&mut self, dt_s: f64) {
        // Read pack current/voltage first so fast-charging guards use fresh telemetry.
        if let Some(ref fd) = self.current_now_fd {
            if let Some(v) = fd.read_int() {
                self.battery_current_ua = v;
            }
        }
        if let Some(ref fd) = self.voltage_now_fd {
            if let Some(v) = fd.read_int() {
                self.battery_voltage_uv = v;
            }
        }

        let charge_current_ua = self.charge_current_ua();
        let fast_charging = charge_current_ua >= FAST_CHARGE_CURRENT_UA;

        let mut readings: [Option<i64>; 7] = [None; 7];
        let mut valid_count = 0usize;

        let mut cell_read = false;
        let mut board_read = false;
        let mut pump_read = false;

        for (slot, &idx) in self.vsensor_indices.iter().enumerate() {
            if idx < 0 {
                continue;
            }
            if let Some(raw_mc) = self.zones[idx as usize].read_int() {
                readings[slot] = Some(raw_mc);
                valid_count += 1;

                if idx == self.battery_zone_idx {
                    self.battery_temp = raw_mc;
                }
                if idx == self.cell_idx {
                    self.cell_temp = raw_mc;
                    cell_read = true;
                }
                if idx == self.board_idx {
                    self.board_temp = raw_mc;
                    board_read = true;
                }
                if idx == self.chg_therm_idx {
                    self.charger_therm = raw_mc;
                    pump_read = true;
                }
            }
        }

        // Only read charging role zones not already captured in the VSENSOR0 pass.
        if !cell_read {
            if self.cell_idx >= 0 {
                if let Some(v) = self.zones[self.cell_idx as usize].read_int() {
                    self.cell_temp = v;
                }
            } else {
                self.cell_temp = self.battery_temp;
            }
        }
        if !board_read && self.board_idx >= 0 {
            if let Some(v) = self.zones[self.board_idx as usize].read_int() {
                self.board_temp = v;
            }
        }
        if !pump_read && self.chg_therm_idx >= 0 {
            if let Some(v) = self.zones[self.chg_therm_idx as usize].read_int() {
                self.charger_therm = v;
            }
        }

        // Cross-validate cell NTC against board/charge-pump BEFORE VSENSOR0 fusion
        // so a high-current battery NTC droop cannot drag down either charge_temp or VSENSOR0.
        let (fused_charge_temp, effective_cell_mc, droop_detected) = self.charge_temp_guard.fuse(
            self.cell_temp,
            self.board_temp,
            self.charger_therm,
            self.board_offset_mc,
            self.w_cell,
            self.w_board,
            charge_current_ua,
            dt_s,
        );
        self.charge_temp = fused_charge_temp;
        if droop_detected {
            if readings[0].is_some() {
                readings[0] = Some(effective_cell_mc);
            }
            if self.droop_log_counter % DROOP_LOG_PERIOD == 0 {
                warn!(
                    "Sensor: false cell droop rejected during {:.1}A fast charge (cell={:.1}°C board={:.1}°C cp={:.1}°C -> cT={:.1}°C)",
                    charge_current_ua as f64 / 1_000_000.0,
                    self.cell_temp as f64 / 1000.0,
                    self.board_temp as f64 / 1000.0,
                    self.charger_therm as f64 / 1000.0,
                    self.charge_temp as f64 / 1000.0,
                );
            }
            self.droop_log_counter = self.droop_log_counter.wrapping_add(1);
        } else {
            self.droop_log_counter = 0;
        }

        if let Some(raw_vsensor) = compute_vsensor0_raw(&readings, fast_charging) {
            self.vsensor0 = self.vsensor_fused_filter.update_dt(raw_vsensor, dt_s);
        } else if self.battery_zone_idx >= 0 {
            self.vsensor0 = self.vsensor_fused_filter.update_dt(effective_cell_mc + 2000, dt_s);
            warn!("VSENSOR0 degraded: only {} sensors valid, fallback to battery temp", valid_count);
        }
    }

    pub fn charge_current_ua(&self) -> i64 {
        (-self.battery_current_ua).max(0)
    }

    pub fn net_current_ua(&self) -> i64 {
        -self.battery_current_ua
    }

    /// Re-bind sensor roles and fusion weights only when tuning actually changes.
    pub fn apply_tuning(&mut self, t: &crate::config::ChargeTuning) {
        if self.cell_name != t.cell_sensor {
            if let Some(j) = self.zones.iter().position(|z| z.name == t.cell_sensor) {
                self.zones[j].open_if_needed();
                self.cell_idx = j as i32;
                self.cell_name = t.cell_sensor.clone();
            }
        }
        if self.board_name != t.board_sensor {
            if let Some(j) = self.zones.iter().position(|z| z.name == t.board_sensor) {
                self.zones[j].open_if_needed();
                self.board_idx = j as i32;
                self.board_name = t.board_sensor.clone();
            }
        }
        if self.pump_name != t.pump_sensor {
            if let Some(j) = self.zones.iter().position(|z| z.name == t.pump_sensor) {
                self.zones[j].open_if_needed();
                self.chg_therm_idx = j as i32;
                self.pump_name = t.pump_sensor.clone();
            }
        }
        self.board_offset_mc = t.board_offset_mc;
        self.w_cell = t.w_cell;
        self.w_board = t.w_board;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn kalman_converges_to_stable_value() {
        let mut kf = KalmanFilter::new();
        let mut out = 0i64;
        for i in 0..50 {
            let noise = if i % 2 == 0 { 500 } else { -500 };
            out = kf.update(40_000 + noise);
        }
        assert!((out - 40_000).abs() < 1000,
            "Kalman did not converge: {} (expected ~40000)", out);
    }

    #[test]
    fn kalman_rate_estimation() {
        let mut kf = KalmanFilter::new();
        for i in 0..10 {
            kf.update(30_000 + i * 1000);
        }
        let rate = kf.rate();
        assert!(rate > 500.0 && rate < 1500.0,
            "rate {} mC/s outside expected ~1000", rate);
    }

    #[test]
    fn kalman_rate_accurate_at_idle_dt() {
        let mut kf = KalmanFilter::new();
        // +3°C every 3 seconds = true 1000 mC/s rate during screen-off polling.
        for i in 0..10 {
            kf.update_dt(30_000 + i * 3000, 3.0);
        }
        let rate = kf.rate();
        assert!(rate > 700.0 && rate < 1300.0,
            "idle 3s dt rate {} mC/s outside ~1000", rate);
    }

    #[test]
    fn kalman_predict_ahead() {
        let mut kf = KalmanFilter::new();
        for i in 0..20 {
            kf.update(30_000 + i * 1000);
        }
        let pred = kf.predict(4.0);
        let current = kf.update(50_000);
        assert!((pred - current - 4000).abs() < 2000,
            "predict {} vs current {} — delta {} (expected ~4000)",
            pred, current, pred - current);
    }

    #[test]
    fn vsensor_not_stuck_at_25c_with_missing_sensor() {
        let weights: [i64; 7] = [242, 424, -165, 715, -228, 222, -268];
        let temps:   [i64; 7] = [35000, 36000, 34000, 0, 38000, 33000, 40000];

        let mut weighted_sum: i64 = 0;
        let mut active_weight_sum: i64 = 0;
        let mut valid = 0usize;
        for i in 0..7 {
            if i == 3 { continue; }
            weighted_sum += temps[i] * weights[i];
            active_weight_sum += weights[i];
            valid += 1;
        }
        assert_eq!(valid, 6);
        assert!(active_weight_sum > 0);

        let vsensor = weighted_sum / active_weight_sum + 1034;
        assert!(vsensor > 20_000 && vsensor < 60_000,
            "vsensor {} implausible (stuck at 25°C?)", vsensor);
        assert_eq!(vsensor, 27_756);
    }

    #[test]
    fn vsensor0_idle_matches_stock_ols() {
        // Real idle readings captured on POCO F7 (onyx):
        // battery=34.8, pa0=36.8, pa1=37.2, quiet=37.0, charger=38.2, wifi=37.0, cpu=38.6
        let readings = [
            Some(34_800), Some(36_800), Some(37_200), Some(37_000),
            Some(38_200), Some(37_000), Some(38_600),
        ];
        let mut stock_sum = 0i64;
        let mut stock_w = 0i64;
        for (r, &w) in readings.iter().zip(VSENSOR_WEIGHTS.iter()) {
            stock_sum += r.unwrap() * w;
            stock_w += w;
        }
        let stock = stock_sum / stock_w + VSENSOR_COMPENSATION;
        let guarded = compute_vsensor0_raw(&readings, false).unwrap();
        assert_eq!(guarded, stock, "idle VSENSOR0 must preserve exact stock OLS calibration");
    }

    #[test]
    fn vsensor0_no_false_drop_under_120w_charger_spike() {
        // Baseline before plugging 120W charger.
        let idle = [
            Some(35_000), Some(36_500), Some(36_800), Some(36_500),
            Some(37_500), Some(36_500), Some(37_500),
        ];
        let base = compute_vsensor0_raw(&idle, false).unwrap();

        // 45s into 120W fast charging: charger_therm surges +28°C (37.5 -> 65.5°C)
        // while 6500 mAh pack and chassis only rose +0.8°C.
        let surge = [
            Some(35_800), Some(37_300), Some(37_500), Some(37_300),
            Some(65_500), Some(37_200), Some(38_000),
        ];

        // Prove raw unguarded stock OLS falsely drops by >5°C.
        let raw_stock = surge.iter().zip(VSENSOR_WEIGHTS.iter())
            .map(|(r, &w)| r.unwrap() * w).sum::<i64>()
            / VSENSOR_WEIGHTS.iter().sum::<i64>()
            + VSENSOR_COMPENSATION;
        assert!(
            raw_stock < base - 5_000,
            "stock OLS should reproduce the >5°C false drop (base={} raw={})",
            base, raw_stock
        );

        // Guarded VSENSOR0 must NOT drop — it should rise smoothly above baseline.
        let guarded = compute_vsensor0_raw(&surge, true).unwrap();
        assert!(
            guarded >= base,
            "120W charger spike falsely dropped VSENSOR0: base={} -> guarded={}",
            base, guarded
        );
    }

    #[test]
    fn vsensor0_no_sudden_jump_when_120w_cp_throttles() {
        // Peak 120W heat soak right before CP governor throttles:
        // chassis at 41.5°C, charger_therm at 65°C.
        let pre_throttle = [
            Some(40_500), Some(41_800), Some(41_500), Some(41_600),
            Some(65_000), Some(41_200), Some(42_000),
        ];
        // 15s after CP throttles: charger_therm cools rapidly 65°C -> 46°C while chassis stays 41.8°C.
        let post_throttle = [
            Some(40_800), Some(42_000), Some(41_700), Some(41_800),
            Some(46_000), Some(41_400), Some(42_000),
        ];

        let before = compute_vsensor0_raw(&pre_throttle, true).unwrap();
        let after = compute_vsensor0_raw(&post_throttle, true).unwrap();
        let jump = after - before;
        assert!(
            jump.abs() < 1_500,
            "VSENSOR0 jumped unexpectedly on CP throttle: before={} after={} (delta={})",
            before, after, jump
        );
    }

    #[test]
    fn charge_temp_rejects_false_ntc_droop_at_120w() {
        let mut guard = ChargeTempGuard::new();
        // Seed at 36.0°C cell, 39.0°C board, 39.0°C CP before 120W ramp.
        let (t0, _, droop0) = guard.fuse(36_000, 39_000, 39_000, 6_000, 800, 200, 1_000_000, 1.0);
        assert!(!droop0);
        assert!(t0 >= 35_000);

        // 120W (20A) kicks in: cell NTC falsely droops 36°C -> 31°C (-5°C) while
        // batt_therm rises to 48°C and charger_therm rises to 62°C.
        let mut min_ct = i64::MAX;
        let mut saw_droop = false;
        for sec in 1..=20 {
            let fake_cell = 36_000 - (sec * 250).min(5_000);
            let board = 39_000 + sec * 450; // 39 -> 48°C
            let pump = 39_000 + sec * 1_150; // 39 -> 62°C
            let (ct, _, droop) = guard.fuse(
                fake_cell, board, pump, 6_000, 800, 200, 20_000_000, 1.0,
            );
            saw_droop |= droop;
            min_ct = min_ct.min(ct);
        }
        assert!(saw_droop, "ChargeTempGuard must detect false cell NTC droop under 20A");
        assert!(
            min_ct >= 35_500,
            "charge_temp must not drop under false NTC droop (min_ct={})",
            min_ct
        );

        // Unplug (0A) and cool down: guard must immediately release and track real cooling.
        let (t_cool, _, droop_cool) = guard.fuse(32_000, 34_000, 33_000, 6_000, 800, 200, 0, 1.0);
        assert!(!droop_cool);
        assert!(
            t_cool <= 32_000,
            "unplugged cooling must not stay latched high (t_cool={})",
            t_cool
        );
    }
}
