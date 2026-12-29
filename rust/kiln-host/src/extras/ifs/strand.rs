//! klipper/extras/ifs.py: what became of a strand that isn't simply loaded
//! or parked (Kiln v1.3.1-rc6). The strand a swap or unload moves is saved
//! before it moves (`_note_strand_move`), so a power cut in it is known
//! after the start (`_load_strand_move`, `_settle_strand_open`) and the
//! next load pulls it back (`_pull_tube_left`). The loaded strand's end
//! past the IFS feeder (`_watch_loaded_end`, `_note_pushed_end`): pushed
//! out, not pulled. A spool that ended in a swap (`_check_ran_dry`), and
//! the unloads refused in a running print (`_refuse_printing`).

use kiln_serial::log;

use super::model::{IfsError, LOADED_END_TIME, MAX_CHANNELS, PREFEED_KEEP};
use super::prim::{self, OpError};
use super::refill::{check_refill, head_empty, toolhead_runout};
use super::state::{ifs, Ifs};
use super::{backend, exit_in_callback, find, ops, with_mutex};
use crate::extras::filament_switch_sensor::RunoutRef;
use crate::gcode::{cerr, is_internal, CResult};
use crate::printer::Host;
use crate::pyval::PyVal;

impl Ifs {
    // IFS._end_value: ifs_loaded_end, negative for a loose end
    #[optimize(size)]
    pub fn end_value(&self) -> i64 {
        if self.end_loose { -self.loaded_end } else { self.loaded_end }
    }
}

// IFS._load_variables' ifs_loaded_end
#[optimize(size)]
pub fn load_end(s: &mut Ifs, v: Option<&PyVal>) {
    let end = match v {
        None | Some(PyVal::None | PyVal::Bool(false)) => 0,
        Some(PyVal::Int(i)) => i64::try_from(*i).unwrap_or(i64::MAX),
        // no slot: the poll clears it
        Some(_) => i64::MAX,
    };
    if end == 0 {
        return;
    }
    s.saved_end = end; // another slot's: the poll clears it
    if s.channel != 0 && (end == s.channel || end == -s.channel) {
        s.loaded_end = s.channel;
        s.end_loose = end < 0;
    }
}

// IFS._load_strand_move: the last session's strand_move. The old slot
// still recorded: its unload was under way; nothing recorded: the new
// slot's load was
#[optimize(size)]
pub fn load_move(s: &mut Ifs, v: Option<&PyVal>) {
    let Some(PyVal::List(l) | PyVal::Tuple(l)) = v else { return };
    let slot = |v: &PyVal| match v {
        PyVal::Int(i) if (0..=MAX_CHANNELS as i128).contains(i) => Some(*i as i64),
        _ => None,
    };
    let [a, b] = l.as_slice() else { return };
    let (Some(old), Some(new)) = (slot(a), slot(b)) else { return };
    s.strand_move = Some((old, new));
    if s.find_open || s.tube_blocked {
        return;
    }
    if old != 0 && s.channel == old && old != new {
        s.strand_open = old;
    } else if new != 0 && s.channel == 0 {
        s.strand_open = new;
    }
}

// IFS._note_strand_move: before the strand of slot old (0: none) moves
// out, or that of new in
#[optimize(size)]
pub fn note_move(h: &mut Host, old: i64, new: i64) -> Result<(), OpError> {
    let s = ifs(h);
    s.strand_open = 0;
    s.tube_left = 0;
    if s.cfg.head_sensor.is_some() && s.strand_move != Some((old, new)) {
        s.strand_move = Some((old, new));
        let v = PyVal::List(vec![PyVal::Int(old as i128), PyVal::Int(new as i128)]);
        h.ifs_save_variable("ifs_strand_move", &v).map_err(OpError::Gcode)?;
    }
    Ok(())
}

// IFS._drop_strand_move: nothing is under way any more; kept while
// Klipper is shut down. A refused save is logged (Err: internal only)
#[optimize(size)]
pub fn drop_move(h: &mut Host) -> CResult {
    ifs(h).strand_open = 0;
    if ifs(h).strand_move.is_none() || h.printer.in_shutdown_state {
        return Ok(());
    }
    ifs(h).strand_move = None;
    match h.ifs_save_variable("ifs_strand_move", &PyVal::None) {
        Err(e) if !is_internal(&e) => {
            log::info(&format!("ifs: ifs_strand_move not cleared: {}", e.0));
            Ok(())
        }
        r => r,
    }
}

// IFS._note_maybe_cut: the unload of slot chan failed from its cut on, and
// the toolhead still has filament: a cut strand doesn't reach the nozzle.
// "adopted" (loaded again by a print's start or a load), and the unload stays
// saved as under way, for the next start
#[optimize(size)]
pub fn note_maybe_cut(h: &mut Host, chan: i64) -> CResult {
    let s = ifs(h);
    if s.cut_source.is_empty() {
        s.cut_source = s.channel_source.clone();
    }
    s.channel_source = "adopted".into();
    log::info(&format!("ifs: the unload of slot {chan} failed with filament at the toolhead: maybe cut"));
    if h.printer.in_shutdown_state {
        return Ok(());
    }
    match save_maybe_cut(h, chan) {
        Err(OpError::Gcode(e)) if !is_internal(&e) => {
            log::info(&format!("ifs: slot {chan} maybe cut, not saved: {}", e.0));
            Ok(())
        }
        Err(OpError::Gcode(e)) => Err(e),
        // (only SAVE_VARIABLE runs)
        Err(e) => Err(cerr(ops::op_text(&e))),
        Ok(()) => Ok(()),
    }
}

#[optimize(size)]
fn save_maybe_cut(h: &mut Host, chan: i64) -> Result<(), OpError> {
    let adopted = Some("adopted".to_string());
    if ifs(h).saved_source != adopted {
        h.ifs_save_variable("ifs_loaded_source", &PyVal::opt_str(&adopted)).map_err(OpError::Gcode)?;
        ifs(h).saved_source = adopted;
    }
    note_move(h, chan, 0)
}

// IFS._trust_strand: RESUME FORCE=1: the user says the strand that is maybe
// cut reaches the nozzle. The next print still loads it again
#[optimize(size)]
pub fn trust_strand(h: &mut Host) -> CResult {
    if ifs(h).cut_source.is_empty() {
        return Ok(());
    }
    ifs(h).cut_source.clear();
    drop_move(h)
}

// IFS._settle_strand_open: the strand the last session left moving, once
// the toolhead sensor has reported (the caller holds the G-code mutex)
#[optimize(size)]
pub fn settle_strand_open(h: &mut Host) -> CResult {
    if ifs(h).pushed_end != 0 {
        record_pushed_end(h)?;
    }
    let slot = ifs(h).strand_open;
    if slot == 0 {
        return Ok(());
    }
    let Some(head) = prim::head_known(h) else { return Ok(()) };
    ifs(h).strand_open = 0;
    if head {
        // Maybe cut, or not in the extruder's gears yet: "adopted", saved
        // before the move is dropped
        if ifs(h).channel != 0 {
            log::info(&format!("ifs: stopped while slot {slot}'s strand was moving, filament at the toolhead: maybe cut"));
            h.ifs_set_channel_moved(slot, "adopted", true)?;
            return drop_move(h);
        }
        log::info(&format!("ifs: the load of slot {slot} reached the toolhead before the stop: recorded"));
        h.ifs_set_channel_moved(slot, "adopted", true)?;
        drop_move(h)?;
        h.respond_info(
            &format!("IFS: slot {slot} recorded as loaded: its load was under way when the printer stopped, and the toolhead has filament"),
            true,
        );
        return Ok(());
    }
    let s = ifs(h);
    s.tube_left = slot;
    s.start_slot = 0;
    log::info(&format!("ifs: stopped while slot {slot}'s strand was moving, the toolhead is empty: it may be in the tube"));
    h.respond_info(
        &format!(
            "IFS: the printer stopped while slot {slot}'s filament was moving: it may sit in the tube above the toolhead. The next load or unload pulls it back first"
        ),
        true,
    );
    Ok(())
}

// IFS._record_pushed_end: the old end a pre-feed left in the toolhead is
// recorded as its slot, so the next load or unload pushes it out
#[optimize(size)]
fn record_pushed_end(h: &mut Host) -> CResult {
    let slot = std::mem::take(&mut ifs(h).pushed_end);
    if ifs(h).channel != 0 || prim::head_known(h) != Some(true) {
        return Ok(());
    }
    h.ifs_set_channel(slot, "adopted")?;
    let s = ifs(h);
    s.loaded_end = slot;
    s.end_loose = true;
    save_loaded_end(h)?;
    h.respond_info(
        &format!(
            "IFS: the new filament of slot {slot} pushed the end of the old one into the toolhead. The next load or unload pushes it out at the purge box first"
        ),
        true,
    );
    Ok(())
}

// IFS._prefeed_back: the pre-feed's back-off (back moves the strand). A strand
// fed less than that has an old end in front of it, or was parked: first only
// as far as it stays in the feeder, the rest once the toolhead is clear
#[optimize(size)]
pub fn prefeed_back(
    h: &mut Host, chan: i64, fed: f64, mut back: impl FnMut(&mut Host, f64) -> Result<(), OpError>,
) -> Result<(), OpError> {
    let full = ifs(h).cfg.prefeed_backoff;
    // (at least so far that the sensor lets go of a strand of its own)
    let first = full.min((fed - PREFEED_KEEP).max(PREFEED_KEEP));
    back(h, first)?;
    if !note_pushed_end(h, chan, first) && first < full {
        back(h, full - first)?;
    }
    Ok(())
}

// IFS._note_pushed_end: the pre-feed reached the toolhead and backed off gap
// mm, and the sensor still sees filament: the end of the slot's old spool,
// too short for the feeder, pushed there by the new strand
#[optimize(size)]
fn note_pushed_end(h: &mut Host, chan: i64, gap: f64) -> bool {
    if ifs(h).channel != 0 || prim::head_known(h) != Some(true) {
        return false;
    }
    let settle = ifs(h).cfg.find_settle;
    if settle != 0. {
        let t = h.monotonic() + settle;
        h.pause(t);
    }
    if prim::head_known(h) != Some(true) {
        return false;
    }
    log::info(&format!("ifs: pre-feed channel {chan}: the toolhead sensor still sees filament after the back-off: an old end"));
    let s = ifs(h);
    s.pushed_end = chan;
    s.end_gap = gap;
    true
}

// IFS._poll_save: func (it saves variables) from a poll's timer, under the
// G-code mutex; a command running now: the next poll does it. A refused
// save (Klipper going down) must not end the timer
#[optimize(size)]
pub fn poll_save(h: &mut Host, who: &str, func: fn(&mut Host) -> CResult) {
    if h.gcode_mutex.test() {
        return;
    }
    h.gcode_mutex_lock();
    let r = func(h);
    h.gcode_mutex_unlock();
    match r {
        Err(e) if is_internal(&e) => exit_in_callback(who, &e.0),
        Err(e) => log::warning(&format!("ifs: not saved: {}", e.0)),
        Ok(()) => {}
    }
}

// IFS._watch_print's part: the strand left moving, a pushed end
#[optimize(size)]
pub fn watch(h: &mut Host) {
    let s = ifs(h);
    if (s.pushed_end != 0 && !s.busy) || (s.strand_open != 0 && prim::head_known(h).is_some()) {
        poll_save(h, "_watch_print", settle_strand_open);
    }
    if ifs(h).tube_left != 0 && prim::head_known(h) == Some(true) {
        ifs(h).tube_left = 0;
    }
}

// IFS._watch_loaded_end: from the status poll: the loaded slot reads empty
// at the IFS with its strand in the toolhead, for LOADED_END_TIME: the
// strand's end is past the feeder
#[optimize(size)]
pub fn watch_loaded_end(h: &mut Host, eventtime: f64) {
    if ifs(h).loaded_end != 0 {
        if head_empty(h) {
            let s = ifs(h);
            s.loaded_end = 0;
            s.end_loose = false;
        }
        return;
    }
    let s = ifs(h);
    let chan = s.channel;
    let gone = s.channels().contains(&chan)
        && s.st("silk_state").is_some()
        && !s.present().contains(&chan)
        && prim::head_known(h) == Some(true)
        // MCU mode: a slot without its sensor reads empty too
        && (!ifs(h).is_mcu_mode || h.printer.has_object(&format!("temperature_sensor ifs_spool{chan}_inlet")));
    let s = ifs(h);
    let (since, over) = end_count(s.end_since, chan, gone, eventtime);
    s.end_since = since;
    if over {
        s.loaded_end = chan;
        log::info(&format!("ifs: slot {chan} ran out: the end of its strand has left the feeder"));
    }
}

// _watch_loaded_end's count: end_since after this poll, and if the time is
// over
#[optimize(size)]
fn end_count(since: Option<(i64, f64)>, chan: i64, gone: bool, eventtime: f64) -> (Option<(i64, f64)>, bool) {
    match since {
        _ if !gone => (None, false),
        Some((c, t)) if c == chan => {
            if eventtime - t >= LOADED_END_TIME {
                (None, true)
            } else {
                (since, false)
            }
        }
        _ => (Some((chan, eventtime)), false),
    }
}

// IFS._handle_request_restart: what the polls found while a long command
// held the G-code mutex; that command restarts now
#[optimize(size)]
pub fn request_restart(h: &mut Host) -> CResult {
    if ifs(h).end_value() != ifs(h).saved_end {
        if let Err(e) = save_loaded_end(h) {
            if is_internal(&e) {
                return Err(e);
            }
            log::warning(&format!("ifs: not saved: {}", e.0));
        }
    }
    Ok(())
}

// IFS._save_loaded_end
#[optimize(size)]
pub fn save_loaded_end(h: &mut Host) -> CResult {
    let s = ifs(h);
    s.saved_end = s.end_value();
    let v = if s.saved_end != 0 { PyVal::Int(s.saved_end as i128) } else { PyVal::None };
    h.ifs_save_variable("ifs_loaded_end", &v)
}

// IFS._pull_tube_left: before slot new (0: none) is loaded, the toolhead
// empty: the strand the last session left in the tube back into its lane.
// Failing, the tube is blocked and the error names the slot
#[optimize(size)]
pub fn pull_tube_left(h: &mut Host, new: i64, head: Option<bool>) -> Result<(), OpError> {
    let slot = std::mem::take(&mut ifs(h).tube_left);
    if slot == 0 || slot == new || head != Some(false) || !ifs(h).present().contains(&slot) {
        return Ok(());
    }
    h.respond_info(&format!("IFS: pulling slot {slot}'s filament back out of the tube first"), true);
    let what = format!("pull slot {slot} back from the tube");
    let r = (|| {
        prim::select(h, slot)?;
        prim::track(h, Some("unloading"), Some("unloading"), Some(slot));
        let s = ifs(h);
        let (length, speed) = (-(s.unload_len() + s.tube_len()), s.cfg.unload_speed);
        find::lane_move(h, slot, length, speed, &what)
    })();
    let Err(e) = r else { return Ok(()) };
    let internal = match &e {
        OpError::Gcode(g) => is_internal(g),
        OpError::Ifs(x) => x.msg.starts_with(crate::gcode::INTERNAL),
        _ => false,
    };
    if internal || e.not_ported() || h.printer.in_shutdown_state {
        return Err(e);
    }
    ops::set_channel(h, 0)?;
    let s = ifs(h);
    s.tube_blocked = true;
    s.tube_slot = slot;
    h.ifs_save_variable("ifs_tube_blocked", &PyVal::Bool(true)).map_err(OpError::Gcode)?;
    let way = tube_way_out(h, slot);
    Err(IfsError::new(
        format!("{}; slot {slot}'s strand may still sit in the tube above the toolhead sensor. {way}", ops::op_text(&e)),
        e.ifs().is_none_or(|x| x.fault),
    )
    .into())
}

// IFS._clear_way: slot chan's first load try failed and it is backed off:
// pull the strands that may be in its way (in_the_way) back as far as a
// pre-feed that reaches the toolhead does, then select chan again. One that
// doesn't move stays marked: the load's error names it
#[optimize(size)]
pub fn clear_way(h: &mut Host, chan: i64) -> Result<(), OpError> {
    let slots = ifs(h).in_the_way(chan);
    for &slot in &slots {
        h.respond_info(
            &format!("IFS: slot {slot}'s filament may be in the way where the tubes meet (its pre-feed ended about there): pulling it back"),
            true,
        );
        let what = format!("pull slot {slot} back");
        let r = (|| {
            prim::select(h, slot)?;
            prim::track(h, Some("unloading"), Some("unloading"), Some(slot));
            let c = &ifs(h).cfg;
            let back = if c.prefeed_backoff != 0. { c.prefeed_backoff } else { c.backoff_length };
            let speed = c.unload_speed;
            find::lane_move(h, slot, -back, speed, &what)
        })();
        match r {
            Ok(()) => ifs(h).prefeed_short &= !(1 << (slot - 1)),
            Err(e) if e.ifs().is_some() && !e.not_ported() && !ifs(h).stop_requested => {
                log::info(&format!("ifs: {what}: {}", ops::op_text(&e)));
                if !ifs(h).is_mcu_mode {
                    super::serial::request(h, super::serial::fcode::RESET)?;
                    let t = ifs(h).cfg.select_timeout;
                    super::stock::wait_ready_ex(h, t, &what, true)?;
                }
            }
            Err(e) => return Err(e),
        }
    }
    if !slots.is_empty() {
        prim::select(h, chan)?;
        prim::track(h, Some("feeding"), Some("loading"), Some(chan));
    }
    Ok(())
}

// IFS._tube_way_out: what to do about a strand in the tube above the
// toolhead (slot 0: not known whose). IFS_FIND_HEAD_SLOT is refused in a
// print and a pause
#[optimize(size)]
pub fn tube_way_out(h: &mut Host, slot: i64) -> String {
    if h.ifs_print_holds_printer() {
        return "Pull it out by hand, then IFS_SET_CHANNEL CHANNEL=0".into();
    }
    let slot = if slot != 0 { slot.to_string() } else { "n (the slot it is from)".into() };
    format!("IFS_FIND_HEAD_SLOT SLOT={slot} pulls it back; pulled out by hand: IFS_SET_CHANNEL CHANNEL=0")
}

// IFS._refuse_tube_left: a feed that isn't a load, with the last session's
// strand maybe in the tube
#[optimize(size)]
pub fn refuse_tube_left(h: &mut Host, chan: i64) -> CResult {
    settle_strand_open(h)?;
    let left = ifs(h).tube_left;
    if left != 0 && left != chan {
        let way = tube_way_out(h, left);
        return Err(cerr(format!(
            "IFS: slot {left}'s filament may sit in the tube above the toolhead (the printer stopped while it was moving): {way}"
        )));
    }
    Ok(())
}

// IFS._hand_in_print: a print runs and this command isn't from its file:
// the console, the screen, a macro started there. Only the file's reader
// knows: a command that waited for RESUME runs before print_stats says
// "printing" (still "paused")
#[optimize(size)]
pub fn hand_in_print(h: &mut Host) -> bool {
    h.vsd.is_some() && h.vsd().is_active() && !h.vsd().cmd_from_sd
}

// IFS._refuse_printing: taking the filament out of the toolhead by hand
// while a print runs (`what`: "without filament"; a load: with another's)
#[optimize(size)]
pub fn refuse_printing(h: &mut Host, cmd: &str, what: &str) -> CResult {
    if hand_in_print(h) {
        return Err(cerr(format!(
            "{cmd}: refused while a print runs, it would go on {what}. Pause the print first (PAUSE), then send it again"
        )));
    }
    Ok(())
}

// IFS._say_runout: a runout that no refill follows: why the print paused
#[optimize(size)]
pub fn say_runout(h: &mut Host) {
    if prim::head_known(h) != Some(false) || !h.ifs_print_holds_printer() {
        return;
    }
    let msg = match ifs(h).channel {
        0 => "IFS: no filament in the toolhead: the print is paused. Load a slot (IFS_LOAD SLOT=n), then RESUME".to_string(),
        c => format!(
            "IFS: slot {c} ran out, no filament in the toolhead: the print is paused. New filament into the slot, load it (IFS_LOAD SLOT={c}), then RESUME"
        ),
    };
    h.respond_info(&msg, true);
}

// IFS._check_ran_dry: after a swap: the end of slot chan's filament passed
// the toolhead sensor during it, while its runout was off: the same runout
// is started here, before the file's next line
#[optimize(size)]
pub fn check_ran_dry(h: &mut Host, chan: i64) -> CResult {
    let Some(i) = toolhead_runout(h) else { return Ok(()) };
    let r = &h.pkg_e.filament_sensors[i].runout_helper;
    if r.sensor_enabled == 0
        || r.filament_present
        || !r.has_runout_gcode
        || r.min_event_systime == kiln_reactor::NEVER
        || !(ifs(h).refill_busy || h.ifs_in_print())
        || head_settled(h)? != Some(false)
        || !head_empty(h)
    {
        return Ok(());
    }
    if ifs(h).refill_busy {
        // Paused; the refill's own RESUME must not follow
        return Err(cerr(format!("slot {chan} ran out too while it was loaded")));
    }
    if h.pause.as_ref().is_some_and(|p| p.is_paused) {
        return Ok(());
    }
    log::info(&format!("ifs: slot {chan} ran out during the swap: runout"));
    h.respond_info(&format!("IFS: slot {chan}'s filament ended during the colour change"), true);
    // Auto-refill: another slot takes over, as when a poll had seen it
    match with_mutex(h, |h| backend(h).query_status(h)) {
        Ok(()) => {
            let t = h.monotonic();
            check_refill(h, t);
        }
        Err(e) if e.not_ported => return Err(cerr(e.msg)),
        Err(e) => log::info(&format!("ifs: status after the swap failed: {}", e.msg)),
    }
    if h.pause.is_some() && h.pkg_e.filament_sensors[i].runout_helper.runout_pause {
        h.send_pause_command();
    }
    h.pkg_e.filament_sensors[i].runout_helper.min_event_systime = kiln_reactor::NEVER;
    h.reactor.register_callback("_runout_event_handler [toolhead]", move |h: &mut Host, et| h.runout_event_handler(RunoutRef::Adc(i), et), kiln_reactor::NOW);
    Ok(())
}

// _head_settled() in a command: an IfsError there is klippy's internal
// error
#[optimize(size)]
fn head_settled(h: &mut Host) -> Result<Option<bool>, kiln_motion::CommandError> {
    ops::head_settled(h).map_err(|e| match e {
        OpError::Gcode(g) => g,
        OpError::Ifs(x) | OpError::HeadNotClear(x) | OpError::SlotEmpty(x) | OpError::Fault(x) => find::raised(x),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    // test_ifs.py print_faults: known after 4 s without a gap, not before
    #[test]
    #[optimize(size)]
    fn end_count_as_python() {
        let first = end_count(None, 1, true, 1.);
        assert_eq!(first, (Some((1, 1.)), false));
        assert_eq!(end_count(first.0, 1, false, 2.), (None, false));
        assert_eq!(end_count(first.0, 1, true, 2.9), first);
        assert_eq!(end_count(first.0, 1, true, 3.), (None, true));
        assert_eq!(end_count(first.0, 2, true, 5.), (Some((2, 5.)), false));
    }
}
