//! klipper/extras/ifs.py (Kiln v1.0.1-next c783e3df) in MCU mode: the
//! IFS on Klipper firmware ([mcu ifs], generic-flashforge-ifs.cfg). The
//! slot presence from the inlet sensors (_query_status_mcu, package I0),
//! and package I1's motion: the selector (homed on its flag, then moved
//! to a slot or its release position) and the feeder in short
//! manual_stepper moves (_mcu_feed, _mcu_move), the MCU branches of the
//! primitives. Everything goes through MANUAL_STEPPER G-code, as the
//! Python runs it with run_script_from_command.

use std::collections::VecDeque;

use kiln_motion::py::{max2, min2};
use kiln_serial::log;

use super::model::{self, Fast, IfsError, MCU_FEED_STEP_TIME, MCU_WATCH_STEP, STATE_READY, UNIT_CHANNELS, WHEEL_REPORT, WHEEL_STEP, WHEEL_STILL};
use super::prim::{self, fmt, run, OpError};
use super::state::{self, ifs};
use super::Backend;
use crate::gcode::{is_internal, CResult};
use crate::printer::Host;
use crate::pyval::PyVal;

/// A temperature sensor's reading (raw counts), None without the object
#[optimize(size)]
fn read(h: &mut Host, name: &str) -> Result<Option<f64>, IfsError> {
    let t = h.monotonic();
    match h.get_status(name, t) {
        Some(Ok(st)) => Ok(Some(match state::status_get(&st, "temperature") {
            Some(PyVal::Float(f)) => *f,
            Some(PyVal::Int(i)) => *i as f64,
            _ => 2048.0,
        })),
        _ if h.printer.has_object(name) => Err(IfsError::not_ported(&format!("the status of '{name}'"))),
        _ => Ok(None),
    }
}

/// MCU mode (the IFS on Klipper firmware)
pub struct McuBackend;

impl Backend for McuBackend {
    #[optimize(size)]
    fn connect_now(&self, _h: &mut Host) -> Result<String, IfsError> {
        Err(IfsError::not_ported("an IFS serial connect in MCU mode"))
    }
    #[optimize(size)]
    fn close(&self, _h: &mut Host) {}
    // IFS._query_status_mcu: the inlet and stall sensors (temperature
    // sensors on the IFS board's ADCs)
    #[optimize(size)]
    fn query_status(&self, h: &mut Host) -> Result<(), IfsError> {
        let mut silk_mask = 0i64;
        let mut silk_counts = vec![0i128; 4];
        let mut stall_counts = vec![0i128; 4];
        for idx in 0..UNIT_CHANNELS as usize {
            let chan = idx + 1;
            if let Some(temp) = read(h, &format!("temperature_sensor ifs_spool{chan}_inlet"))? {
                if temp < 900.0 || temp > 3100.0 {
                    silk_mask |= 1 << idx;
                }
                silk_counts[idx] = temp as i128;
            }
            if let Some(temp) = read(h, &format!("temperature_sensor ifs_spool{chan}_stall"))? {
                stall_counts[idx] = temp as i128;
            }
        }
        let s = ifs(h);
        s.silk[..4].copy_from_slice(&silk_counts);
        s.stall[..4].copy_from_slice(&stall_counts);
        // Like the stock firmware: a spool counts as inserted when it goes
        // in, not while it sits there (none at start), until acknowledged
        if let Some(before) = s.mcu_present {
            let new = silk_mask & !before;
            if new != 0 {
                let chans: Vec<String> = model::mask_channels(Some(new), UNIT_CHANNELS).iter().map(|c| c.to_string()).collect();
                let counts: Vec<String> = silk_counts.iter().map(|c| c.to_string()).collect();
                log::info(&format!("ifs: inserted [{}] (inlets [{}], before mask {before})", chans.join(", "), counts.join(", ")));
            }
            s.mcu_inserted |= new;
        }
        s.mcu_inserted &= silk_mask;
        s.mcu_present = Some(silk_mask);
        let chan = if s.mcu_selected != 0 { s.mcu_selected } else { s.channel };
        s.last_status = vec![
            ("FFS_state".into(), STATE_READY as i128),
            ("silk_state".into(), silk_mask as i128),
            // Where the selector points; not homed yet: the loaded slot
            ("chan".into(), chan as i128),
            ("ffs_channels_insert".into(), s.mcu_inserted as i128),
            ("stall_state".into(), 0),
        ];
        Ok(())
    }
    #[optimize(size)]
    fn request(&self, _h: &mut Host, cmd: &str) -> Result<String, IfsError> {
        Err(IfsError::not_ported(&format!("an IFS request ({cmd}) in MCU mode")))
    }
    #[optimize(size)]
    fn poll_counts(&self, _h: &mut Host) -> Result<(), IfsError> {
        Ok(())
    }

    // IFS._select, MCU branch: home the selector once, then move it to
    // the slot; the feeder on. Selected, not loaded (self.channel is set
    // once a load has succeeded)
    #[optimize(size)]
    fn select(&self, h: &mut Host, chan: i64) -> Result<(), OpError> {
        home_selector(h)?;
        prim::track(h, Some("selecting"), Some("selecting"), Some(chan));
        let (sel, feeder, dist) = names_dist(h);
        let target_pos = (chan - 1) as f64 * dist;
        run(h, &format!("MANUAL_STEPPER STEPPER={sel} ENABLE=1 MOVE={} SPEED=10 ACCEL=100", kiln_py::fmt_f(target_pos, 2)))?;
        run(h, &format!("MANUAL_STEPPER STEPPER={sel} ENABLE=0"))?;
        run(h, &format!("MANUAL_STEPPER STEPPER={feeder} ENABLE=1"))?;
        let s = ifs(h);
        s.mcu_selected = chan;
        s.set_st("FFS_state", STATE_READY as i128);
        s.set_st("chan", chan as i128);
        Ok(())
    }

    // IFS._release, MCU branch: the selector to the slot's release
    // position, both motors off
    #[optimize(size)]
    fn release(&self, h: &mut Host, chan: i64, phase: &str) -> Result<(), OpError> {
        home_selector(h)?;
        prim::track(h, Some(phase), Some("selecting"), Some(chan));
        let (sel, feeder, dist) = names_dist(h);
        let target_pos = (chan - 1) as f64 * dist + ifs(h).cfg.selector_release_offset;
        run(h, &format!("MANUAL_STEPPER STEPPER={sel} ENABLE=1 MOVE={} SPEED=10 ACCEL=100", kiln_py::fmt_f(target_pos, 2)))?;
        run(h, &format!("MANUAL_STEPPER STEPPER={sel} ENABLE=0"))?;
        run(h, &format!("MANUAL_STEPPER STEPPER={feeder} ENABLE=0"))?;
        let s = ifs(h);
        // at the slot's release position
        s.mcu_selected = chan;
        s.set_st("FFS_state", STATE_READY as i128);
        Ok(())
    }

    // IFS._clear_inserted, MCU branch
    #[optimize(size)]
    fn clear_inserted(&self, h: &mut Host, chan: i64) -> Result<(), OpError> {
        ifs(h).mcu_inserted &= !(1 << (chan - 1));
        Ok(())
    }

    // IFS._wait_ready, MCU branch: nothing to wait for
    #[optimize(size)]
    fn wait_ready(&self, h: &mut Host, _timeout: f64, _what: &str) -> Result<(), OpError> {
        ifs(h).set_st("FFS_state", STATE_READY as i128);
        Ok(())
    }

    // IFS._unload_start, MCU branch: done when it returns (as F11 is on
    // the serial link), cut by IFS_STOP
    #[optimize(size)]
    fn unload_start(&self, h: &mut Host, chan: i64, length: f64, speed: f64, timeout: Option<f64>, extrude: bool) -> Result<(), OpError> {
        // timeout or self.unload_timeout
        let timeout = timeout.filter(|t| *t != 0.).unwrap_or(ifs(h).cfg.unload_timeout);
        mcu_move(h, -length, speed, &format!("unload channel {chan}"), timeout, extrude)?;
        let feeder = ifs(h).cfg.feeder_name.clone();
        run(h, &format!("MANUAL_STEPPER STEPPER={feeder} ENABLE=0"))
    }

    // IFS._feed_until_head, MCU branch: last_feed the mm fed when the
    // sensor saw it (the moves still queued then run on), else the mm fed
    #[optimize(size)]
    fn feed_until_head(&self, h: &mut Host, _chan: i64, length: f64, speed: f64, what: &str, _start: f64, fast: bool) -> Result<bool, OpError> {
        let timeout = ifs(h).load_limit();
        ifs(h).load_fed = true;
        let (moved, reached) = mcu_feed(h, length, speed, Stop::HeadPresent, what, timeout, false, fast.then_some(MCU_WATCH_STEP))?;
        let s = ifs(h);
        s.last_feed = if reached { s.mcu_stop_at.unwrap_or(moved) } else { moved };
        Ok(reached)
    }

    // IFS._retract_until_clear, MCU branch: the mm retracted when the
    // sensor cleared (the queued moves pull a little further)
    #[optimize(size)]
    fn retract_until_clear(&self, h: &mut Host, _chan: i64, length: f64, speed: f64, what: &str, extrude: bool, must_clear: bool, _start: f64) -> Result<Option<f64>, OpError> {
        let timeout = ifs(h).cfg.unload_timeout;
        let (moved, clear) = mcu_feed(h, -length, speed, Stop::HeadClear, what, timeout, extrude, None)?;
        if !clear && prim::head_has_filament(h)? == Some(true) {
            if !must_clear {
                return Ok(None);
            }
            return Err(OpError::HeadNotClear(IfsError::new(format!("{what}: filament still in the toolhead"), true)));
        }
        let s = ifs(h);
        Ok(Some(if clear { s.mcu_stop_at.unwrap_or(moved) } else { moved }))
    }

    // IFS._load, MCU branch: the first try's fast part (load_plan), then short moves until
    // the toolhead sensor; a failed attempt backs off backoff_length
    #[optimize(size)]
    fn load(&self, h: &mut Host, chan: i64, length: f64, speed: f64, mut fast: Option<Fast>, mut left: f64) -> Result<(), OpError> {
        let retries = prim::load_retries(h, fast);
        let mut attempt = 0;
        while attempt <= retries {
            prim::track(h, Some("feeding"), Some("loading"), Some(chan));
            let r = (|| -> Result<(), OpError> {
                if let Some(f) = fast
                    && prim::fast_load(h, chan, length, f)?
                {
                    return Ok(());
                }
                if !prim::feed_until_head(h, chan, left, speed, &format!("load channel {chan}"), false)? {
                    // Nothing else stops the feeder (no stall detection on
                    // it): a strand the sensor never sees runs the full
                    // length
                    return Err(prim::length_limit(chan, length));
                }
                Ok(())
            })();
            match r {
                Ok(()) => return Ok(()),
                Err(e) if e.ifs().is_some() && !e.not_ported() => {
                    if attempt >= retries {
                        return Err(e);
                    }
                    super::stock::note_load_retry(h, chan, &e.ifs().unwrap().msg, attempt, retries, fast.take().map(|_| speed));
                    left = length;
                    let (b, u) = {
                        let c = &ifs(h).cfg;
                        (c.backoff_length, c.unload_speed)
                    };
                    prim::unload_start(h, chan, b, u, None, false)?;
                    if attempt == 0 {
                        super::strand::clear_way(h, chan)?;
                    }
                }
                Err(e) => return Err(e),
            }
            attempt += 1;
        }
        Ok(())
    }

    // IFS._push, MCU branch: feeder and extruder together, in short moves,
    // so IFS_STOP cuts the push
    #[optimize(size)]
    fn push(&self, h: &mut Host, _chan: i64, length: f64, speed: f64) -> Result<(), OpError> {
        let timeout = ifs(h).cfg.unload_timeout;
        mcu_move(h, length, speed, "push", timeout, true)?;
        let feeder = ifs(h).cfg.feeder_name.clone();
        run(h, &format!("MANUAL_STEPPER STEPPER={feeder} ENABLE=0"))
    }
}

/// (selector, feeder, selector_channel_dist)
#[optimize(size)]
fn names_dist(h: &mut Host) -> (String, String, f64) {
    let c = &ifs(h).cfg;
    (c.selector_name.clone(), c.feeder_name.clone(), c.selector_channel_dist)
}

// IFS._home_selector: once (until a reset or an error): back off the
// flag, then onto it; STOP_ON_ENDSTOP=home raises when the endstop does
// not fire, and then nothing is moved on the selector
#[optimize(size)]
fn home_selector(h: &mut Host) -> Result<(), OpError> {
    if ifs(h).selector_homed {
        return Ok(());
    }
    prim::track(h, Some("homing"), Some("homing"), Some(0));
    let sel = ifs(h).cfg.selector_name.clone();
    let r = (|| -> CResult {
        h.run_script_from_command(&format!("MANUAL_STEPPER STEPPER={sel} ENABLE=1 SET_POSITION=0"))?;
        h.run_script_from_command(&format!("MANUAL_STEPPER STEPPER={sel} MOVE=-10.24 SPEED=5 ACCEL=100 STOP_ON_ENDSTOP=try_inverted_home"))?;
        h.run_script_from_command(&format!("MANUAL_STEPPER STEPPER={sel} SET_POSITION=0"))?;
        h.run_script_from_command(&format!("MANUAL_STEPPER STEPPER={sel} MOVE=45 SPEED=5 ACCEL=100 STOP_ON_ENDSTOP=home"))
    })();
    if let Err(e) = r {
        // except self.gcode.error (an internal error goes up as it is)
        if is_internal(&e) {
            return Err(OpError::Gcode(e));
        }
        run(h, &format!("MANUAL_STEPPER STEPPER={sel} ENABLE=0"))?;
        return Err(IfsError::new(format!("selector homing: the endstop did not fire ({})", e.0), true).into());
    }
    run(h, &format!("MANUAL_STEPPER STEPPER={sel} SET_POSITION=0"))?;
    ifs(h).selector_homed = true;
    Ok(())
}

/// The STOP() of _mcu_feed
#[derive(Clone, Copy, PartialEq)]
pub enum Stop {
    /// lambda: False (_mcu_move)
    Never,
    /// lambda: bool(self._head_has_filament())
    HeadPresent,
    /// lambda: self._head_has_filament() is False
    HeadClear,
}

impl Stop {
    #[optimize(size)]
    fn check(self, h: &mut Host) -> Result<bool, OpError> {
        Ok(match self {
            Stop::Never => false,
            Stop::HeadPresent => prim::head_has_filament(h)? == Some(true),
            Stop::HeadClear => prim::head_has_filament(h)? == Some(false),
        })
    }
}

/// mcu.estimated_print_time(eventtime) of the main MCU
#[optimize(size)]
fn estimated_print_time(h: &Host, eventtime: f64) -> f64 {
    h.mh.th.mcu.estimated_print_time(eventtime)
}

// IFS._mcu_feed: the feeder LENGTH mm (negative: back) at SPEED mm/min
// until STOP() is true: short moves, the next queued while one runs (a
// manual_stepper move can't be cut short). Returns (mm moved, stopped);
// self.mcu_stop_at the mm moved when STOP() was seen. EXTRUDE: the
// extruder moves with it. MAX_STEP: the most mm of one move
#[allow(clippy::too_many_arguments)]
#[optimize(size)]
pub fn mcu_feed(h: &mut Host, length: f64, speed: f64, stop: Stop, what: &str, timeout: f64, extrude: bool, max_step: Option<f64>) -> Result<(f64, bool), OpError> {
    let speed_mms = max2(1.0, speed / 60.);
    let mut step = max2(1., speed_mms * MCU_FEED_STEP_TIME);
    if let Some(m) = max_step {
        step = min2(step, m);
    }
    let sign = if length < 0. { -1. } else { 1. };
    let total = length.abs();
    let end = h.monotonic() + timeout;
    let s = ifs(h);
    s.mcu_stop_at = None;
    s.wheel_seen = None;
    // Not the first two reports: they may be from the move before
    let wheel_from = end - timeout + 2. * WHEEL_REPORT;
    let feeder = ifs(h).cfg.feeder_name.clone();
    run(h, &format!("MANUAL_STEPPER STEPPER={feeder} ENABLE=1 SET_POSITION=0"))?;
    let f = Feed { feeder, speed, speed_mms, step, sign, total, extrude, wheel_from, queued: 0., ends: VecDeque::new() };
    let r = f.run(h, stop, what, end);
    // finally: what's queued runs anyway
    kiln_motion::toolhead::wait_moves(h);
    r
}

/// _mcu_feed's locals
struct Feed {
    feeder: String,
    speed: f64,
    speed_mms: f64,
    step: f64,
    sign: f64,
    total: f64,
    extrude: bool,
    wheel_from: f64,
    queued: f64,
    /// (print time it ends, mm at its start, mm at its end)
    ends: VecDeque<(f64, f64, f64)>,
}

impl Feed {
    // _mcu_feed.queue_move
    #[optimize(size)]
    fn queue_move(&mut self, h: &mut Host) -> Result<f64, OpError> {
        let pos = min2(self.total, self.queued + self.step);
        let f = &self.feeder;
        let script = if self.extrude {
            // SYNC=0, so the extruder step starts with the feeder step;
            // the bare SYNC=1 then waits for both
            format!(
                "MANUAL_STEPPER STEPPER={f} MOVE={} SPEED={} ACCEL=500 SYNC=0\nM83\nG1 E{} F{}\nMANUAL_STEPPER STEPPER={f} SYNC=1",
                fmt(self.sign * pos),
                fmt(self.speed_mms),
                fmt(self.sign * (pos - self.queued)),
                fmt(self.speed)
            )
        } else {
            format!("MANUAL_STEPPER STEPPER={f} MOVE={} SPEED={} ACCEL=500", fmt(self.sign * pos), fmt(self.speed_mms))
        };
        run(h, &script)?;
        let t = h.mh.th.get_last_move_time();
        self.ends.push_back((t, self.queued, pos));
        Ok(pos)
    }

    // _mcu_feed.moved_at: back from the end of the move running then, at
    // the feed speed
    #[optimize(size)]
    fn moved_at(&self, h: &Host, now: f64) -> f64 {
        let t = estimated_print_time(h, now);
        for &(t1, p0, p1) in &self.ends {
            if t < t1 {
                return max2(p0, p1 - (t1 - t) * self.speed_mms);
            }
        }
        self.ends.back().map_or(self.queued, |e| e.2)
    }

    // _mcu_feed's try block
    #[optimize(size)]
    fn run(mut self, h: &mut Host, stop: Stop, what: &str, end: f64) -> Result<(f64, bool), OpError> {
        loop {
            while self.queued < self.total && self.ends.len() < 2 {
                self.queued = self.queue_move(h)?;
            }
            if self.ends.is_empty() {
                if stop.check(h)? {
                    ifs(h).mcu_stop_at = Some(self.queued);
                    return Ok((self.queued, true));
                }
                return Ok((self.queued, false));
            }
            // Wait for the oldest move to end, watching the sensor
            loop {
                prim::check_stop(h, what)?;
                let now = h.monotonic();
                if now >= self.wheel_from {
                    see_wheel(h)?;
                }
                if stop.check(h)? {
                    let at = self.moved_at(h, now);
                    ifs(h).mcu_stop_at = Some(at);
                    return Ok((self.queued, true));
                }
                if now >= end {
                    return Err(IfsError::new(format!("{what} timed out"), true).into());
                }
                if estimated_print_time(h, now) >= self.ends[0].0 {
                    break;
                }
                let poll = ifs(h).cfg.sensor_poll;
                h.pause(now + poll);
            }
            self.ends.pop_front();
        }
    }
}

// IFS._see_wheel: the selected slot's wheel reading into wheel_seen
#[optimize(size)]
fn see_wheel(h: &mut Host) -> Result<(), IfsError> {
    let name = format!("temperature_sensor ifs_spool{}_stall", ifs(h).mcu_selected);
    if let Some(now) = read(h, &name)? {
        let s = ifs(h);
        s.wheel_seen = Some(s.wheel_seen.map_or((now, now), |(lo, hi)| (min2(lo, now), max2(hi, now))));
    }
    Ok(())
}

// IFS._wheel_span
#[optimize(size)]
pub fn wheel_span(h: &mut Host) -> f64 {
    ifs(h).wheel_seen.map_or(0., |(lo, hi)| hi - lo)
}

// IFS._check_pulled: slot chan's wheel read the same all through the tube
// pull: jammed, or a whole turn from one report to the next. Three readings
// at rest, a third of a turn apart, tell: the same all along is an error, as
// the stock IFS's stall; a later one differs: the tube pull once more
#[optimize(size)]
pub fn check_pulled(h: &mut Host, chan: i64, tube: f64, tube_speed: f64, what: &str) -> Result<(), OpError> {
    let pull = ifs(h).wheel_seen;
    let mut seen = pull;
    let mut i = 0;
    loop {
        if i > 0 {
            let us = ifs(h).cfg.unload_speed;
            prim::unload_start(h, chan, WHEEL_STEP, us, None, false)?;
        }
        // The second report from now was measured at rest
        let t = h.monotonic() + 2.5 * WHEEL_REPORT;
        h.pause(t);
        prim::check_stop(h, what)?;
        ifs(h).wheel_seen = seen;
        see_wheel(h)?;
        seen = ifs(h).wheel_seen;
        if wheel_span(h) >= WHEEL_STILL || i == 2 {
            break;
        }
        i += 1;
    }
    let ((a, b), (c, d)) = (pull.unwrap_or_default(), seen.unwrap_or_default());
    let f = |v: f64| kiln_py::fmt_f(v, 0);
    log::info(&format!("ifs: {what}: the wheel read {}-{} in the tube pull, {}-{} with reading {} at rest", f(a), f(b), f(c), f(d), i + 1));
    if wheel_span(h) < WHEEL_STILL {
        return Err(IfsError::new(format!("{what}: slot {chan}'s strand does not move back (its wheel in the IFS stands still)"), true).into());
    }
    if i > 0 {
        prim::unload_start(h, chan, tube, tube_speed, None, false)?;
        let ut = ifs(h).cfg.unload_timeout;
        prim::wait_ready(h, ut, what)?;
    }
    Ok(())
}

// IFS._mcu_move: _mcu_feed with a hard stop: IFS_STOP or a timeout
// switches the feeder off at once (the short moves already queued run on
// the disabled driver). Returns the mm moved
#[optimize(size)]
pub fn mcu_move(h: &mut Host, length: f64, speed: f64, what: &str, timeout: f64, extrude: bool) -> Result<f64, OpError> {
    match mcu_feed(h, length, speed, Stop::Never, what, timeout, extrude, None) {
        Ok((moved, _)) => Ok(moved),
        Err(e) if e.ifs().is_some() && !e.not_ported() => {
            let feeder = ifs(h).cfg.feeder_name.clone();
            run(h, &format!("MANUAL_STEPPER STEPPER={feeder} ENABLE=0"))?;
            Err(e)
        }
        Err(e) => Err(e),
    }
}
