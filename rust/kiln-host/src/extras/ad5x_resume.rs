//! Kiln's klipper/extras/ad5x_resume.py (v1.0.1-next c783e3df; Kiln
//! v1.1.0's f3dc9ba1, 99dfb98e and d8036831 since stage 8 S0; v1.2.2-fixes
//! 3633036a: the nozzle guard armed after M24; Kiln 05b05fd4: more than
//! 4 gcode_position components, E where axis_map says): power-loss
//! recovery. While an SD print runs its state (virtual_sdcard, gcode_move,
//! the toolhead, heaters, the part fan, bed_mesh, ifs) is taken at every
//! new layer and every `interval` (rc6-powercut), before a line of the file
//! that prints: virtual_sdcard.rs calls `before_line` for each. It is
//! written ahead as JSON to `state_file`.tmp and renamed when the moves
//! before it are carried out, at a new layer when the nozzle leaves the old
//! one (`mark`, `release`). A file whose lines aren't understood: under the
//! G-code mutex between any two lines, as before. A nozzle that stays up:
//! `watch_lift`, `watch_down`; a pause's own lift: `watch_pause`; the tool
//! map and the loaded slot: `watch_ifs`, `restore_map` (rc6 fix-resume).
//! RESUME_INTERRUPTED continues it with a G-code script (QUERY_ENDSTOPS,
//! _KILN_RESUME_Y_BACKOFF, _KILN_RESUME_MESH, _KILN_RESUME_SELECT),
//! CLEAR_INTERRUPTED forgets it. A state file `check_state` refuses is
//! ignored with a message. Stage 7 package R; Kiln's bugs are kept (D7).
//!
//! The state file is whatever JSON a fixture or a crash left, so the
//! port reads it as Python values (pyval.rs) with Python's exceptions for
//! a value of the wrong type (`Exc`): a ready handler's exception is
//! klippy's "Internal error during ready callback: str(e)".
//!
//! The tick is a wall-clock timer. In batch mode klippy runs it at
//! klippy:ready and then 10 s of wall time later, which a batch run
//! doesn't reach: kiln-host runs the first tick and then stops it there
//! (the batch clock jumps to the next timer, so a periodic tick would
//! write state files klippy never writes). In live mode it runs as
//! Python's.

use std::cell::{Cell, RefCell};
use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::kiln::Plain;
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_config::pyos::relpath;
use kiln_motion::py;
use kiln_reactor::{Timer, NEVER, NOW};
use kiln_serial::log;

use crate::gcode::{self, cerr, internal, CResult};
use kiln_motion::CommandError;
use crate::load;
use crate::printer::Host;
use crate::pyval::{self, PyExc, PyVal};
use crate::webhooks::request::{dict_get_str, dict_set};

const FORMAT: i128 = 1;
/// A new layer: the G-code Z of a line that prints differs this much (mm)
/// from the last state's
const MIN_LAYER: f64 = 0.039;
/// ... or the toolhead's Z, bed mesh included
const MESH_STEP: f64 = 0.1;
/// At most this many new layers in as many seconds
const TAKES: usize = 4;
/// Seconds from a state to one taken only for the bed mesh's Z
const MESH_EVERY: f64 = 5.;
/// How often to look whether a macro lifts the nozzle off the layer, or one
/// that stayed up comes down again (s)
const LIFT_LOOK: f64 = 0.1;
/// Z further than this (mm) from where the print stopped: no resume; while
/// a print of this session runs, the place is only known to the last look
/// (each second), maybe in the middle of a Z hop
const Z_MOVED: f64 = 0.05;
const Z_MOVED_PRINT: f64 = 1.;
/// The nozzle up at rest this far (mm) from the Z on file: written again
const Z_SAME: f64 = 0.02;
/// A Z offset lowered in a pause by more than this (mm) isn't resumed with:
/// moves of up to `interval` seconds are printed again, and the nozzle would
/// press into them by as much
const STEP_KEPT: f64 = 0.1;
const LIFT_MOVED: &str = "the nozzle was being lifted or lowered when it stopped";
const PAUSE_MOVED: &str = "Z moved after the print was paused";
const OLD_PLACE: &str = "the file has gone on to another height since its place was saved, in lines Kiln can't read";
const RESUME_MOVED: &str = "it was being continued and the nozzle was on its way up or down";
/// Further than this (mm) off the axes: the steps don't tell where it stopped
const XY_OFF: f64 = 5.;
/// How long a resume waits for that to be on the eMMC before Z moves (s)
const WRITE_WAIT: f64 = 2.;

pub const COMMANDS: [&str; 7] = ["RESUME_INTERRUPTED", "CLEAR_INTERRUPTED", "_KILN_RESUME_SELECT", "_KILN_RESUME_MESH", "_KILN_RESUME_Y_BACKOFF", "_KILN_RESUME_Z", "_KILN_Z_STEP_SET"];

/// Ad5xResume._mark's list: the print time at which the moves queued so far
/// end, once Klipper has planned them
type Mark = Rc<Cell<Option<f64>>>;

/// ad5x_resume.Ad5xResume (Host.pkg_r.resume)
pub struct Ad5xResume {
    /// as klippy names it (expanduser)
    pub state_file: String,
    pub interval: f64,
    pub lift: f64,
    pub prime: f64,
    /// state of an interrupted print
    pub saved: Option<PyVal>,
    /// file position of the last save
    pub last_pos: Option<i128>,
    /// print_stats state seen last
    pub last_state: Option<String>,
    pub saved_at: Option<f64>,
    /// (number, state, mark): not on file yet
    pub taken: Vec<(u32, PyVal, Mark)>,
    /// of the last states
    pub take_times: [Option<f64>; TAKES],
    /// (G-code Z, toolhead Z) of the last state
    pub layer: Option<(f64, f64)>,
    /// the mark of the way off that layer
    pub leave: Option<Mark>,
    /// `interval` is over
    pub want: bool,
    /// (G-code Z, toolhead position, mark) above the layer
    pub stays_up: Option<(f64, [f64; 3], Mark)>,
    /// on_file has the Z of up there: (that G-code Z, the state to go on
    /// file when it changes, number)
    pub lifted: Option<(f64, PyVal, u32)>,
    /// the G-code Z the file's last line left, None: it is moving Z
    pub line_z: Option<f64>,
    /// a line that prints was understood (print_move); until then: E at the
    /// first state (moved_on)
    pub reads: bool,
    pub first_e: Option<f64>,
    /// the nozzle isn't known to be at on_file's Z, the file refuses (offer)
    pub lifting: bool,
    /// ... where it goes: (G-code Z, position, mark)
    pub rise: Option<(f64, [f64; 3], Mark)>,
    // The newest state taken before a lift: that may be over in the G-code
    // and still queued when the state's own moves are carried out
    pub before_lift: u32,
    // (number, state) prepared for up there
    pub ready: Option<(u32, PyVal)>,
    /// the print ended so
    // the file moved Z since _watch_down's last look
    pub z_line: bool,
    pub ended_up: bool,
    /// lift_timer runs
    pub looking: bool,
    /// in a pause at rest, on_file with its Z: the layer's state
    pub paused: Option<PyVal>,
    /// (Z offset, the saved one) at the file's last line: from there on a
    /// pause's steps count (in the state: "before_pause")
    pub line_offset: Option<(f64, PyVal)>,
    /// [step, the saved Z offset before it]: a pause's step this print was
    /// continued without, until the user sets it again
    pub left_out: Option<PyVal>,
    /// the state whose tool map comes back
    pub map_due: Option<PyVal>,
    pub release_timer: Option<Timer<Host>>,
    pub lift_timer: Option<Timer<Host>>,
    /// the marks whose moves Klipper hasn't planned yet, by the id of
    /// their lookahead callback
    marks: Rc<RefCell<Vec<(u64, Mark)>>>,
    /// _before_line runs (not in batch mode)
    pub watch_lines: bool,
    pub pending: Option<PyVal>,
    pub timer: Option<Timer<Host>>,
    /// the state last read or handed over
    pub on_file: Option<PyVal>,
    /// on_file is the running print's
    pub running: bool,
    /// why on_file can't be continued any more ("": it can)
    pub blocked: String,
    /// the Z motors' positions where it stopped
    pub z_base: Vec<f64>,
    /// ... less where Klipper has them
    pub z_offsets: Vec<f64>,
    /// the X, Y and Z motors' positions where the nozzle was when the power
    /// went or a resume put it; None: the state is of this session's print
    pub xy_base: Option<[f64; 3]>,
    /// a resume moves Z, the file says so
    pub moves: bool,
    /// a resume has set X and Y to the state's place and not homed them yet
    /// (None: neither)
    pub xy_false: Option<bool>,
    /// the power cut stopped a strand on its way (the IFS module's
    /// strand_open at the start), until a print runs or a slot is loaded; in
    /// the file too ("strand_cut": the slot)
    pub strand_cut: bool,
    /// in a pause: the last (toolhead position, mark) seen
    pub rests: Option<([f64; 3], Mark)>,
    /// ... whether the IFS module's load or unload may have moved Z since
    pub ifs_moved: bool,
    pub z_limit: f64,
    pub z_homed: bool,
    /// a resume that failed left Z this far off
    pub z_lifted: f64,
    pub resuming: bool,
    /// the state file's writer thread (Kiln resume-nonblock)
    pub writer: Writer,
}

// ---- Python operations on the state's values ----

type Exc = PyExc;
type R<T> = Result<T, Exc>;

#[optimize(size)]
fn exc<T>(ty: &'static str, msg: impl Into<String>) -> R<T> {
    Err(PyExc::new(ty, msg))
}

#[optimize(size)]
fn tname(v: &PyVal) -> &'static str {
    pyval::type_name(v)
}

/// v[key] with a str key
#[optimize(size)]
fn getk<'a>(v: &'a PyVal, key: &str) -> R<&'a PyVal> {
    match v {
        PyVal::Dict(d) => dict_get_str(d, key).map_or_else(|| exc("KeyError", kiln_py::repr_str(key)), Ok),
        PyVal::List(_) => exc("TypeError", "list indices must be integers or slices, not str"),
        PyVal::Tuple(_) => exc("TypeError", "tuple indices must be integers or slices, not str"),
        PyVal::Str(_) => exc("TypeError", "string indices must be integers, not 'str'"),
        v => exc("TypeError", format!("'{}' object is not subscriptable", tname(v))),
    }
}

/// v.get(key, default) of a dict
#[optimize(size)]
fn get_or<'a>(v: &'a PyVal, key: &str, default: &'a PyVal) -> R<&'a PyVal> {
    match v {
        PyVal::Dict(d) => Ok(dict_get_str(d, key).unwrap_or(default)),
        v => exc("AttributeError", format!("'{}' object has no attribute 'get'", tname(v))),
    }
}

/// The items of a list or tuple (iteration of other types: TypeError)
#[optimize(size)]
fn seq(v: &PyVal) -> R<&[PyVal]> {
    match v {
        PyVal::List(l) | PyVal::Tuple(l) => Ok(l),
        v => exc("TypeError", format!("'{}' object is not iterable", tname(v))),
    }
}

/// v[i] (i >= 0)
#[optimize(size)]
fn idx(v: &PyVal, i: usize) -> R<&PyVal> {
    match v {
        PyVal::List(l) => l.get(i).map_or_else(|| exc("IndexError", "list index out of range"), Ok),
        PyVal::Tuple(l) => l.get(i).map_or_else(|| exc("IndexError", "tuple index out of range"), Ok),
        PyVal::Dict(d) => d.iter().find(|(k, _)| k.py_eq(&PyVal::Int(i as i128))).map(|(_, v)| v).map_or_else(|| exc("KeyError", i.to_string()), Ok),
        PyVal::Str(_) => exc("kiln_host.Unsupported", "a str indexed in the state file"),
        v => exc("TypeError", format!("'{}' object is not subscriptable", tname(v))),
    }
}

/// a, b, c = v
#[optimize(size)]
fn unpack(v: &PyVal, n: usize) -> R<&[PyVal]> {
    let l = match v {
        PyVal::List(l) | PyVal::Tuple(l) => l,
        v => return exc("TypeError", format!("cannot unpack non-iterable {} object", tname(v))),
    };
    if l.len() > n {
        return exc("ValueError", format!("too many values to unpack (expected {n}, got {})", l.len()));
    }
    if l.len() < n {
        return exc("ValueError", format!("not enough values to unpack (expected {n}, got {})", l.len()));
    }
    Ok(l)
}

/// A number as a float for arithmetic with a float (int, bool, float)
#[optimize(size)]
fn num(v: &PyVal, op: &str) -> R<f64> {
    match v {
        PyVal::Float(f) => Ok(*f),
        PyVal::Int(_) | PyVal::Bool(_) | PyVal::BigInt(_) => pyval::int_to_float(v).unwrap(),
        PyVal::Str(_) | PyVal::List(_) | PyVal::Tuple(_) if op == "*" => exc("TypeError", "can't multiply sequence by non-int of type 'float'"),
        v => exc("TypeError", format!("unsupported operand type(s) for {op}: '{}' and 'float'", tname(v))),
    }
}

/// "%.Nf" % v
#[optimize(size)]
fn pct_f(v: &PyVal, prec: usize) -> R<String> {
    match v {
        PyVal::Float(_) | PyVal::Int(_) | PyVal::Bool(_) | PyVal::BigInt(_) => Ok(py::fmt_f(num(v, "%")?, prec)),
        v => exc("TypeError", format!("must be real number, not {}", tname(v))),
    }
}

/// "%d" % v
#[optimize(size)]
fn pct_d(v: &PyVal) -> R<String> {
    match v {
        PyVal::Int(i) => Ok(i.to_string()),
        PyVal::BigInt(d) => Ok(d.clone()),
        PyVal::Bool(b) => Ok((*b as i32).to_string()),
        PyVal::Float(f) => kiln_py::fmt_d_float(*f).map_err(|e| {
            let (t, m) = e.split_once(": ").unwrap();
            PyExc::new(if t == "ValueError" { "ValueError" } else { "OverflowError" }, m)
        }),
        v => exc("TypeError", format!("%d format: a real number is required, not {}", tname(v))),
    }
}

/// Python truthiness
#[optimize(size)]
fn truthy(v: &PyVal) -> bool {
    match v {
        PyVal::None => false,
        PyVal::Bool(b) => *b,
        PyVal::Int(i) => *i != 0,
        PyVal::BigInt(_) => true,
        PyVal::Float(f) => *f != 0.,
        PyVal::Str(s) => !s.is_empty(),
        PyVal::Bytes(b) => !b.is_empty(),
        PyVal::List(l) | PyVal::Tuple(l) | PyVal::Set(l) => !l.is_empty(),
        PyVal::Dict(d) => !d.is_empty(),
    }
}

#[optimize(size)]
fn as_str(v: &PyVal) -> R<&str> {
    match v {
        PyVal::Str(s) => Ok(s),
        v => exc("TypeError", format!("expected str, bytes or os.PathLike object, not {}", tname(v))),
    }
}

/// os.path.basename
#[optimize(size)]
fn basename(v: &PyVal) -> R<String> {
    let s = as_str(v)?;
    Ok(s.rsplit('/').next().unwrap_or("").to_string())
}

/// The form a Python exception takes as a command's error
#[optimize(size)]
fn cmd_exc(e: Exc) -> CommandError {
    internal(e.text())
}

/// "%.4f" % v of a float
#[optimize(size)]
fn f4(v: f64) -> String {
    py::fmt_f(v, 4)
}

// ---- load ----

#[optimize(size)]
fn shape_f(o: &Plain, key: &str) -> f64 {
    match o.values.iter().find(|(k, _)| k == key).map(|(_, v)| v) {
        Some(kiln_config::PyVal::Float(v)) => *v,
        Some(kiln_config::PyVal::Int(v)) => *v as f64,
        v => panic!("ad5x_resume: {key} is {v:?}"),
    }
}

// ad5x_resume.load_config (Ad5xResume.__init__)
#[optimize(size)]
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let o = (p.registry.shape("ad5x_resume").load_config.unwrap())(p, config)?;
    let r = {
        let pl = o.downcast_ref::<Plain>().expect("ad5x_resume: kiln-config's Plain");
        let sf = pl.values.iter().find(|(k, _)| k == "state_file").unwrap().1.py_str();
        Ad5xResume {
            state_file: super::save_variables::expanduser(&sf),
            interval: shape_f(pl, "interval"),
            lift: shape_f(pl, "lift"),
            prime: shape_f(pl, "prime"),
            saved: None,
            last_pos: None,
            last_state: None,
            saved_at: None,
            taken: Vec::new(),
            take_times: [None; TAKES],
            layer: None,
            leave: None,
            want: false,
            stays_up: None,
            lifted: None,
            line_z: None,
            reads: false,
            first_e: None,
            lifting: false,
            z_line: false,
            ended_up: false,
            rise: None,
            before_lift: 0,
            ready: None,
            looking: false,
            paused: None,
            line_offset: None,
            left_out: None,
            map_due: None,
            release_timer: None,
            lift_timer: None,
            marks: Rc::default(),
            watch_lines: false,
            pending: None,
            timer: None,
            on_file: None,
            running: false,
            blocked: String::new(),
            z_base: Vec::new(),
            z_offsets: Vec::new(),
            xy_base: None,
            moves: false,
            xy_false: None,
            strand_cut: false,
            rests: None,
            ifs_moved: false,
            z_limit: Z_MOVED,
            z_homed: false,
            z_lifted: 0.,
            resuming: false,
            writer: Writer::default(),
        }
    };
    super::modules(p).borrow_mut().x.pkg_r.resume = Some(r);
    load::on(p, "klippy:ready", |h, _| ready(h).map_err(|e| kiln_config::Error::internal(e.ty, e.msg)));
    // (Kiln resume-nonblock) a write under way ends before the next start
    load::on(p, "klippy:disconnect", |h, _| {
        disconnect(h);
        Ok(())
    });
    load::on(p, crate::events::HOME_RAILS_BEGIN, |h, args| home_begin(h, args).map_err(|e| kiln_config::Error::internal(e.ty, e.msg)));
    load::ported(p, &COMMANDS)?;
    Ok(o)
}

#[optimize(size)]
fn rs(h: &mut Host) -> &mut Ad5xResume {
    h.pkg_r.resume.as_mut().expect("[ad5x_resume]")
}

// ---- state file ----

// check_state's num(v): an int or float, not a bool, finite (math.isfinite
// of an int beyond the float range is an OverflowError)
#[optimize(size)]
fn finite_num(v: &PyVal) -> R<bool> {
    match v {
        PyVal::Float(f) => Ok(f.is_finite()),
        PyVal::Int(_) => Ok(true),
        PyVal::BigInt(_) => pyval::int_to_float(v).unwrap().map(|f| f.is_finite()),
        _ => Ok(false),
    }
}

// check_state's nums(v, n, exact)
#[optimize(size)]
fn finite_nums(v: &PyVal, n: usize, exact: bool) -> R<bool> {
    let PyVal::List(l) = v else { return Ok(false) };
    if if exact { l.len() != n } else { l.len() < n } {
        return Ok(false);
    }
    for x in l.iter().take(n) {
        if !finite_num(x)? {
            return Ok(false);
        }
    }
    Ok(true)
}

#[optimize(size)]
fn is_int(v: &PyVal) -> bool {
    matches!(v, PyVal::Int(_) | PyVal::BigInt(_))
}

// ad5x_resume.check_state: None if st is a state RESUME_INTERRUPTED can
// use, else why not
#[optimize(size)]
pub fn check_state(st: &PyVal) -> R<Option<String>> {
    let PyVal::Dict(d) = st else { return Ok(Some("not a JSON object".into())) };
    let get = |k: &str| dict_get_str(d, k).unwrap_or(&PyVal::None);
    let why = |w: &str| Ok(Some(w.to_string()));
    let fmt = get("format");
    if !fmt.py_eq(&PyVal::Int(FORMAT)) {
        return Ok(Some(format!("format {}, not {FORMAT}", pyval::repr(fmt))));
    }
    if !matches!(get("file"), PyVal::Str(f) if !f.is_empty()) {
        return why("no file");
    }
    let pos_ok = match get("position") {
        PyVal::Int(i) => *i >= 0,
        PyVal::BigInt(b) => !b.starts_with('-'),
        _ => false,
    };
    if !pos_ok {
        return why("no file position");
    }
    // gcode_position: X, Y, Z, E and, since Klipper v0.14, any extra axes
    // (manual_stepper GCODE_AXIS); axis_map says where E is
    for (key, n, exact) in [("gcode_position", 4, false), ("homing_origin", 3, false), ("toolhead_position", 3, true), ("axis_maximum", 3, false)] {
        if !finite_nums(get(key), n, exact)? {
            return Ok(Some(format!("no {key}")));
        }
    }
    let am = get("axis_map");
    if !matches!(am, PyVal::None) {
        let ok = match am {
            PyVal::Dict(m) => m.iter().all(|(k, i)| {
                matches!(k, PyVal::Str(_))
                    && match i {
                        PyVal::Int(i) => *i >= 0,
                        PyVal::BigInt(b) => !b.starts_with('-'),
                        _ => false,
                    }
            }),
            _ => false,
        };
        if !ok {
            return why("bad axis_map");
        }
    }
    let PyVal::List(gp) = get("gcode_position") else { unreachable!("checked above") };
    // ei >= len(gcode_position) or not num(gcode_position[ei])
    let e_ok = match e_index(st)? {
        PyVal::Int(i) if i >= 0 && i < gp.len() as i128 => finite_num(&gp[i as usize])?,
        _ => false,
    };
    if !e_ok {
        return why("no gcode_position E");
    }
    for key in ["time", "speed_factor", "extrude_factor", "speed", "fan"] {
        if !finite_num(get(key))? {
            return Ok(Some(format!("no {key}")));
        }
    }
    for key in ["absolute_coordinates", "absolute_extrude"] {
        if !matches!(get(key), PyVal::Bool(_)) {
            return Ok(Some(format!("no {key}")));
        }
    }
    let v_ok = match get("velocity") {
        PyVal::List(v) if v.len() == 4 => finite_nums(&PyVal::List(v[..3].to_vec()), 3, true)? && (matches!(v[3], PyVal::None) || finite_num(&v[3])?),
        _ => false,
    };
    if !v_ok {
        return why("no velocity limits");
    }
    let h_ok = match get("heaters") {
        PyVal::Dict(h) => {
            let mut ok = true;
            for (_, t) in h {
                if !finite_num(t)? {
                    ok = false;
                    break;
                }
            }
            ok
        }
        _ => false,
    };
    if !h_ok {
        return why("no heater targets");
    }
    let pa = get("pressure_advance");
    if !matches!(pa, PyVal::None) {
        let ok = match pa {
            PyVal::List(l) if l.len() == 2 => matches!(l[0], PyVal::None) || finite_nums(pa, 2, true)?,
            _ => false,
        };
        if !ok {
            return why("bad pressure_advance");
        }
    }
    for key in ["before_pause", "left_out"] {
        let ok = match get(key) {
            PyVal::None => true,
            PyVal::List(l) => l.len() == 2 && finite_num(&l[0])? && (matches!(l[1], PyVal::None) || finite_num(&l[1])?),
            _ => false,
        };
        if !ok {
            return why("bad Z offset step");
        }
    }
    let mesh = get("mesh");
    if !matches!(mesh, PyVal::None) {
        let ok = match mesh {
            PyVal::Dict(m) => {
                let mget = |k: &str| dict_get_str(m, k).unwrap_or(&PyVal::None);
                match mget("points") {
                    PyVal::List(pts) if matches!(mget("params"), PyVal::Dict(_)) && matches!(mget("name"), PyVal::Str(_)) && !pts.is_empty() => {
                        let mut ok = true;
                        for r in pts {
                            let row_ok = match (r, &pts[0]) {
                                (PyVal::List(r), PyVal::List(p0)) if !r.is_empty() && r.len() == p0.len() => {
                                    let mut all = true;
                                    for z in r {
                                        if !finite_num(z)? {
                                            all = false;
                                            break;
                                        }
                                    }
                                    all
                                }
                                _ => false,
                            };
                            if !row_ok {
                                ok = false;
                                break;
                            }
                        }
                        ok
                    }
                    _ => false,
                }
            }
            _ => false,
        };
        if !ok {
            return why("bad bed mesh");
        }
    }
    let ifs = get("ifs");
    if !matches!(ifs, PyVal::None) {
        let ok = match ifs {
            PyVal::Dict(i) => dict_get_str(i, "channel").is_some_and(is_int),
            _ => false,
        };
        if !ok {
            return why("bad IFS state");
        }
    }
    let lay = get("layer");
    if !matches!(lay, PyVal::None) {
        let count = |n: &PyVal| match n {
            PyVal::Int(i) => *i >= 0,
            PyVal::BigInt(b) => !b.starts_with('-'),
            _ => false,
        };
        if !matches!(lay, PyVal::List(l) if l.len() == 2 && l.iter().all(count)) {
            return why("bad layer");
        }
    }
    let top = get("top_z");
    if !matches!(top, PyVal::None) && !finite_num(top)? {
        return why("bad top_z");
    }
    Ok(None)
}

// ad5x_resume.e_index: where E is in st's gcode_position, by the saved
// axis_map (Klipper v0.14 can put extra axes before it), else 3
#[optimize(size)]
fn e_index(st: &PyVal) -> R<PyVal> {
    let none = PyVal::None;
    if let PyVal::Dict(am) = get_or(st, "axis_map", &none)?
        && let Some(i) = dict_get_str(am, "E")
    {
        return Ok(i.clone());
    }
    Ok(PyVal::Int(3))
}

// Ad5xResume._load: a state check_state refuses is logged (and at ready
// said) and ignored
#[optimize(size)]
fn load_state(h: &mut Host, report: bool) -> R<Option<PyVal>> {
    let path = rs(h).state_file.clone();
    let Ok(bytes) = std::fs::read(&path) else { return Ok(None) };
    // open() in text mode (UTF-8, universal newlines), json.load:
    // UnicodeDecodeError and JSONDecodeError are ValueErrors
    let why = match kiln_config::pyjson::decode_utf8(&bytes) {
        Err(e) => format!("not JSON ({e})"),
        Ok(text) => {
            let text = text.replace("\r\n", "\n").replace('\r', "\n");
            match pyval::json_loads_str(&text) {
                Err(e) if e.is_unsupported() => return exc("kiln_host.Unsupported", e.msg),
                Err(e) => format!("not JSON ({})", e.msg),
                Ok(st) => match check_state(&st)? {
                    None => return Ok(Some(st)),
                    Some(w) => w,
                },
            }
        }
    };
    // A file a crash cut short, or one edited by hand: never a shutdown
    let msg = format!("Interrupted print: {path} can't be resumed: {why}. CLEAR_INTERRUPTED removes it.");
    log::warning(&format!("ad5x_resume: {msg}"));
    if report {
        h.respond_info(&msg, true);
    }
    Ok(None)
}

// ---- the writer thread ----
//
// Kiln resume-nonblock (ad5x_resume.StateWriter): the fsync of the state
// file can take most of a second on the AD5X eMMC, and in the reactor
// thread that starved the step queue ("Timer too close"). The state is
// taken in the reactor; json.dumps, the write, fsync and rename run in a
// thread of its own. At most one write is under way, a state handed over
// meanwhile replaces one still waiting. remove() hands the file's removal
// over the same way (at a print's end its last moves may still run): it
// drops a state that waits and bumps an epoch, a write of an older epoch
// drops its file instead of renaming it, and a state handed over after it
// waits until the file is gone. The thread's log lines go through the
// reactor's async callback until klippy's exit. The live replay writes and
// removes in the reactor thread (its trace reads the file after each
// step).

/// A write (open to rename) that takes longer is logged: a slow eMMC
const SLOW_WRITE: f64 = 0.3;
/// How long klippy's exit or restart waits for a write under way
const FLUSH_TIMEOUT: f64 = 5.;

/// How the writer's thread logs: (level, text)
type Report = std::sync::Arc<dyn Fn(u8, String) + Send + Sync>;

#[derive(Default)]
struct WState {
    /// (epoch, path, state, number): not started
    waiting: Option<(u32, String, PyVal, Option<u32>)>,
    /// (number, path, state): not released, oldest first
    held: Vec<(u32, String, PyVal)>,
    /// of the last held state
    number: u32,
    /// the held state in the temporary file: (number, path, how long that
    /// took, None: failed)
    prepared: Option<(u32, String, Option<f64>)>,
    /// the epoch and path of a removal not done yet
    removing: Option<(u32, String)>,
    /// a write or a removal under way
    busy: bool,
    /// bumped by remove()
    epoch: u32,
    stopping: bool,
    /// klippy's exit: the reactor's async callbacks won't run
    exiting: bool,
    /// tests: the file operations done ("rename", "unlink", "sync")
    #[cfg(test)]
    ops: Vec<&'static str>,
    /// tests: a delay before each unlink and rename, inside `files`
    #[cfg(test)]
    file_delay: f64,
}

impl WState {
    #[optimize(size)]
    fn hold(&mut self, path: String, st: PyVal) -> u32 {
        if !self.stopping {
            self.number += 1;
            self.held.push((self.number, path, st));
        }
        self.number
    }

    #[optimize(size)]
    fn take_held(&mut self, number: u32) -> Option<(String, PyVal)> {
        let st = self.held.iter().position(|h| h.0 == number).map(|i| self.held.remove(i));
        self.held.retain(|h| h.0 > number);
        st.map(|(_, path, st)| (path, st))
    }
}

/// The state, its condition, and StateWriter.files: held while the file is
/// renamed or removed, by the thread and by stop() when it gives up on it,
/// never in the reactor
type Shared = std::sync::Arc<(std::sync::Mutex<WState>, std::sync::Condvar, std::sync::Mutex<()>)>;

/// ad5x_resume.StateWriter
#[derive(Default)]
pub struct Writer {
    shared: Shared,
    started: bool,
    /// the reactor's async callback (None: log here, as tests do)
    report: Option<Report>,
    /// tests: a delay in the thread before each write
    #[cfg(test)]
    delay: f64,
}

impl Writer {
    // StateWriter.submit: returns at once
    #[optimize(size)]
    fn submit(&mut self, path: String, st: PyVal) {
        {
            let mut g = self.shared.0.lock().unwrap();
            if g.stopping {
                return;
            }
            g.waiting = Some((g.epoch, path, st, None));
        }
        self.wake();
    }

    // StateWriter.submit(held=True): a state the nozzle hasn't reached yet;
    // the thread writes and syncs the temporary file. Its number for
    // release()
    #[optimize(size)]
    fn submit_held(&mut self, path: String, st: PyVal) -> u32 {
        let n = self.shared.0.lock().unwrap().hold(path, st);
        self.wake();
        n
    }

    // StateWriter.release: the nozzle is there; the held states before this
    // one are out of date. False: it isn't held any more
    #[optimize(size)]
    fn release(&mut self, number: u32) -> bool {
        let found = {
            let mut g = self.shared.0.lock().unwrap();
            if let Some((path, st)) = g.take_held(number)
                && !g.stopping
            {
                g.waiting = Some((g.epoch, path, st, Some(number)));
                true
            } else {
                false
            }
        };
        self.wake();
        found
    }

    // StateWriter.drop: the print stopped before the held states were
    // reached
    #[optimize(size)]
    fn drop_held(&mut self) {
        let had = !std::mem::take(&mut self.shared.0.lock().unwrap().held).is_empty();
        if had {
            self.wake();
        }
    }

    // StateWriter.drop(number): this held state isn't needed any more
    #[optimize(size)]
    fn drop_one(&mut self, number: u32) {
        let had = {
            let mut g = self.shared.0.lock().unwrap();
            let had = !g.held.is_empty();
            g.held.retain(|h| h.0 != number);
            had
        };
        if had {
            self.wake();
        }
    }

    // StateWriter.remove: the thread removes the file; what waits is
    // dropped and a write under way void
    #[optimize(size)]
    fn remove(&mut self, path: String) {
        {
            let mut g = self.shared.0.lock().unwrap();
            if g.stopping {
                return;
            }
            g.epoch = g.epoch.wrapping_add(1);
            g.waiting = None;
            g.held.clear();
            g.removing = Some((g.epoch, path));
        }
        self.wake();
    }

    // StateWriter._wake
    #[optimize(size)]
    fn wake(&mut self) {
        if !self.started {
            self.started = true;
            let shared = self.shared.clone();
            let report = self.report.clone();
            #[cfg(test)]
            let delay = self.delay;
            #[cfg(not(test))]
            let delay = 0.;
            // (a small stack: it formats a log line at most)
            let r = std::thread::Builder::new().name("ad5x_resume-writer".into()).stack_size(64 * 1024).spawn(move || writer_run(&shared, report.as_ref(), delay));
            if let Err(e) = r {
                // no thread: done here; the next one asks for a thread again
                log::error(&format!("ad5x_resume: no writer thread ({e})"));
                self.started = false;
                while let Some(job) = next_job(&self.shared, false) {
                    run_job(&self.shared, None, job, 0.);
                }
                return;
            }
        }
        self.shared.1.notify_all();
    }

    // StateWriter.removing: a removal asked for and not done yet
    #[optimize(size)]
    fn removing(&self) -> bool {
        self.shared.0.lock().unwrap().removing.is_some()
    }

    // StateWriter.idle
    #[optimize(size)]
    fn idle(&self) -> bool {
        let g = self.shared.0.lock().unwrap();
        g.waiting.is_none() && g.removing.is_none() && !g.busy
    }

    // StateWriter.flush: wait until nothing waits or is under way (or the
    // timeout); true if all was done
    #[optimize(size)]
    fn flush(&self, timeout: f64) -> bool {
        let (m, cv, _) = &*self.shared;
        let end = std::time::Instant::now() + std::time::Duration::from_secs_f64(timeout);
        let mut g = m.lock().unwrap();
        while g.waiting.is_some() || g.removing.is_some() || g.busy {
            let now = std::time::Instant::now();
            if now >= end || !self.started {
                return false;
            }
            g = cv.wait_timeout(g, end - now).unwrap().0;
        }
        true
    }

    // StateWriter.stop: klippy's exit or restart; what is due is done,
    // then the thread ends (not joined: it ends on its own once flushed).
    // Past the timeout its work is void, so it can't touch the next start's
    // file, and a removal it didn't get to is done here
    #[optimize(size)]
    fn stop(&self, path: &str, timeout: f64) -> bool {
        {
            let mut g = self.shared.0.lock().unwrap();
            g.exiting = true;
            g.held.clear();
        }
        let done = self.flush(timeout);
        let (m, cv, files) = &*self.shared;
        let owed = {
            let mut g = m.lock().unwrap();
            g.stopping = true;
            if !done {
                g.epoch = g.epoch.wrapping_add(1);
                g.waiting = None;
            }
            g.removing.take()
        };
        cv.notify_all();
        if let Some((_, p)) = owed {
            // self.files.acquire(timeout=1.)
            let end = std::time::Instant::now() + std::time::Duration::from_secs(1);
            loop {
                if let Ok(_f) = files.try_lock() {
                    let _ = std::fs::remove_file(&p);
                    break;
                }
                if std::time::Instant::now() >= end {
                    break;
                }
                std::thread::sleep(std::time::Duration::from_millis(10));
            }
        }
        if !done {
            log::warning(&format!("ad5x_resume: {path} not written within {} s of Klipper's exit", py::fmt_f(timeout, 0)));
        }
        done
    }
}

// StateWriter._report: through the reactor while it runs
#[optimize(size)]
fn report(shared: &Shared, rep: Option<&Report>, level: u8, text: String) {
    let exiting = shared.0.lock().unwrap().exiting;
    match rep {
        Some(r) if !exiting => r(level, text),
        _ => log::log(level, &text),
    }
}

/// What the thread does next
enum Job {
    /// (epoch, path)
    Remove(u32, String),
    /// (epoch, path, state, number)
    Write(u32, String, PyVal, Option<u32>),
    /// (number, path, state)
    Prepare(u32, String, PyVal),
    /// (path)
    Discard(String),
}

// StateWriter._next: the thread's next job. The removal first: what waits
// was handed over after it
#[optimize(size)]
fn pick_job(g: &mut WState) -> Option<Job> {
    if let Some((epoch, path)) = g.removing.clone() {
        return Some(Job::Remove(epoch, path));
    }
    if let Some((epoch, path, st, number)) = g.waiting.take() {
        return Some(Job::Write(epoch, path, st, number));
    }
    match &g.prepared {
        None => g.held.first().cloned().map(|(n, path, st)| Job::Prepare(n, path, st)),
        Some((n, path, _)) if !g.held.iter().any(|h| h.0 == *n) => Some(Job::Discard(path.clone())),
        _ => None,
    }
}

// StateWriter._run's wait: the next job (busy set); None when there is
// none and the writer stops (or `wait` is false)
#[optimize(size)]
fn next_job(shared: &Shared, wait: bool) -> Option<Job> {
    let (m, cv, _) = &**shared;
    let mut g = m.lock().unwrap();
    loop {
        if let Some(job) = pick_job(&mut g) {
            g.busy = true;
            return Some(job);
        }
        if g.stopping || !wait {
            return None;
        }
        g = cv.wait(g).unwrap();
    }
}

// StateWriter._run's body: the job, then busy (and the removal) cleared
#[optimize(size)]
fn run_job(shared: &Shared, rep: Option<&Report>, job: Job, delay: f64) {
    let mut done = None;
    match job {
        Job::Remove(epoch, path) => {
            remove_one(shared, rep, epoch, &path);
            done = Some(epoch);
        }
        Job::Write(epoch, path, st, number) => write_one(shared, rep, (epoch, path, st, number), delay),
        // StateWriter._prepare: one that fails is written, and its error
        // reported, once it is released
        Job::Prepare(number, path, st) => {
            let start = std::time::Instant::now();
            let ok = write_tmp(&path, &st).is_ok();
            #[cfg(test)]
            note(shared, "prepare");
            shared.0.lock().unwrap().prepared = Some((number, path, ok.then(|| start.elapsed().as_secs_f64())));
        }
        // StateWriter._discard
        Job::Discard(path) => {
            shared.0.lock().unwrap().prepared = None;
            let _ = std::fs::remove_file(format!("{path}.tmp"));
        }
    }
    let (m, cv, _) = &**shared;
    let mut g = m.lock().unwrap();
    g.busy = false;
    if done.is_some() && g.removing.as_ref().map(|r| r.0) == done {
        g.removing = None;
    }
    cv.notify_all();
}

// StateWriter._run
#[optimize(size)]
fn writer_run(shared: &Shared, rep: Option<&Report>, delay: f64) {
    while let Some(job) = next_job(shared, true) {
        run_job(shared, rep, job, delay);
    }
}

/// tests: note a file operation, after the test's delay
#[cfg(test)]
#[optimize(size)]
fn note(shared: &Shared, op: &'static str) {
    let d = {
        let mut g = shared.0.lock().unwrap();
        g.ops.push(op);
        g.file_delay
    };
    if d > 0. {
        std::thread::sleep(std::time::Duration::from_secs_f64(d));
    }
}

// StateWriter._remove_one: the file removed, then its folder synced:
// without it the removal reaches the eMMC with the journal's next commit,
// seconds later, and a power cut in between would offer the finished print
#[optimize(size)]
fn remove_one(shared: &Shared, rep: Option<&Report>, epoch: u32, path: &str) {
    {
        let _f = shared.2.lock().unwrap();
        if shared.0.lock().unwrap().removing.as_ref().map(|r| r.0) != Some(epoch) {
            // asked for again, or stop() has done it
            return;
        }
        #[cfg(test)]
        note(shared, "unlink");
        if std::fs::remove_file(path).is_err() {
            return;
        }
    }
    sync_folder(shared, rep, path, "the removal");
}

// StateWriter._sync_folder
#[optimize(size)]
fn sync_folder(shared: &Shared, rep: Option<&Report>, path: &str, what: &str) {
    // os.path.dirname(path) or "."
    let dir = match path.rfind('/') {
        Some(0) => "/",
        Some(i) => path[..i].trim_end_matches('/'),
        None => ".",
    };
    #[cfg(test)]
    note(shared, "sync");
    if let Err(e) = std::fs::File::open(dir).and_then(|f| f.sync_all()) {
        report(shared, rep, log::INFO, format!("ad5x_resume: can't sync {what} of {path}: {}", kiln_serial::sys::py_oserror(&e, dir)));
    }
}

/// st says that the print can't be continued
#[optimize(size)]
fn refuses(st: &PyVal) -> bool {
    matches!(st, PyVal::Dict(d) if dict_get_str(d, "blocked").is_some_and(truthy))
}

// StateWriter._void: asked at the last moment: st must not come on file any
// more, the print was removed or the nozzle has left st's height (a refusal
// waits)
#[optimize(size)]
fn void(g: &WState, epoch: u32, st: &PyVal) -> bool {
    g.epoch != epoch || g.waiting.as_ref().is_some_and(|w| refuses(&w.2)) && !refuses(st)
}

// StateWriter._write_one: a temporary file, fsync, rename while the epoch
// is still the job's, then the folder's fsync: without it the rename reaches
// the eMMC with the journal's next commit, up to 5 s later
#[optimize(size)]
fn write_one(shared: &Shared, rep: Option<&Report>, (epoch, path, st, number): (u32, String, PyVal, Option<u32>), delay: f64) {
    let start = std::time::Instant::now();
    if delay > 0. {
        std::thread::sleep(std::time::Duration::from_secs_f64(delay));
    }
    // already in the temporary file, and how long that took
    let ready = match shared.0.lock().unwrap().prepared.take() {
        Some((n, _, took)) if Some(n) == number => took,
        _ => None,
    };
    let mut renamed = false;
    match save(&path, &st, ready.is_some(), |tmp, path| {
        let _f = shared.2.lock().unwrap();
        if void(&shared.0.lock().unwrap(), epoch, &st) {
            return Ok(false);
        }
        #[cfg(test)]
        note(shared, "rename");
        std::fs::rename(tmp, path)?;
        renamed = true;
        Ok(true)
    }) {
        Err(SaveErr::Os(e)) => report(shared, rep, log::INFO, e),
        Err(SaveErr::Other(e)) => report(shared, rep, log::ERROR, format!("ad5x_resume: writer: {e}")),
        Ok(()) => {
            if renamed {
                sync_folder(shared, rep, &path, "the new state");
            }
            let took = start.elapsed().as_secs_f64() + ready.unwrap_or(0.);
            if took > SLOW_WRITE {
                report(shared, rep, log::WARNING, format!("ad5x_resume: saving {path} took {} s (slow storage; Klipper went on meanwhile)", py::fmt_f(took, 3)));
            }
        }
    }
}

enum SaveErr {
    /// the "can't save" line of an OSError
    Os(String),
    /// json.dump's exception (TYPE: msg)
    Other(String),
}

// StateWriter._write_tmp
#[optimize(size)]
fn write_tmp(path: &str, st: &PyVal) -> Result<(), SaveErr> {
    use std::io::Write;
    let tmp = format!("{path}.tmp");
    let os = |e| os_err(path, e);
    let mut f = std::fs::File::create(&tmp).map_err(os)?;
    // json.dump(st, f)
    let mut text = String::new();
    pyval::json_encode(st, pyval::JSON_DEFAULT, &mut text).map_err(|e| SaveErr::Other(e.text()))?;
    f.write_all(text.as_bytes()).and_then(|_| f.flush()).and_then(|_| f.sync_all()).map_err(os)
}

#[optimize(size)]
fn os_err(path: &str, e: std::io::Error) -> SaveErr {
    // str(OSError): the file name of the call that failed
    let tmp = format!("{path}.tmp");
    let name = if std::path::Path::new(&tmp).exists() { path } else { &tmp };
    SaveErr::Os(format!("ad5x_resume: can't save {path}: {}", kiln_serial::sys::py_oserror(&e, name)))
}

// The file operations of StateWriter._write_one: the tmp file written and
// synced (unless it is `ready`), then `rename(tmp, path)` (false: not
// renamed); the tmp file removed unless renamed
#[optimize(size)]
fn save(path: &str, st: &PyVal, ready: bool, rename: impl FnOnce(&str, &str) -> std::io::Result<bool>) -> Result<(), SaveErr> {
    let tmp = format!("{path}.tmp");
    let r = if ready { Ok(()) } else { write_tmp(path, st) };
    let r = r.and_then(|_| rename(&tmp, path).map(|_| ()).map_err(|e| os_err(path, e)));
    if std::path::Path::new(&tmp).exists() {
        // void, or a failed write: drop the file
        let _ = std::fs::remove_file(&tmp);
    }
    r
}

// Ad5xResume._write
#[optimize(size)]
fn write_state(h: &mut Host, st: PyVal) {
    rs(h).on_file = Some(st.clone());
    submit_state(h, st);
}

// self.writer.submit(st): in the writer's thread; the live replay's here
#[optimize(size)]
fn submit_state(h: &mut Host, st: PyVal) {
    let path = rs(h).state_file.clone();
    if crate::live::replay::active() {
        match save(&path, &st, false, |tmp, path| std::fs::rename(tmp, path).map(|_| true)) {
            Ok(()) => {}
            Err(SaveErr::Os(e)) => log::info(&e),
            Err(SaveErr::Other(e)) => log::error(&format!("ad5x_resume: writer: {e}")),
        }
        return;
    }
    writer(h).submit(path, st);
}

// self.writer.submit(st, held=True) / release(number) / drop(); the live
// replay writes at the release, in the reactor thread
#[optimize(size)]
fn submit_held(h: &mut Host, st: PyVal) -> u32 {
    let path = rs(h).state_file.clone();
    if crate::live::replay::active() {
        return rs(h).writer.shared.0.lock().unwrap().hold(path, st);
    }
    writer(h).submit_held(path, st)
}

#[optimize(size)]
fn release_held(h: &mut Host, number: u32) -> bool {
    if crate::live::replay::active() {
        let held = rs(h).writer.shared.0.lock().unwrap().take_held(number);
        let found = held.is_some();
        if let Some((_, st)) = held {
            submit_state(h, st);
        }
        return found;
    }
    writer(h).release(number)
}

#[optimize(size)]
fn drop_held(h: &mut Host) {
    if crate::live::replay::active() {
        rs(h).writer.shared.0.lock().unwrap().held.clear();
        return;
    }
    writer(h).drop_held();
}

#[optimize(size)]
fn drop_one(h: &mut Host, number: u32) {
    if crate::live::replay::active() {
        rs(h).writer.shared.0.lock().unwrap().held.retain(|h| h.0 != number);
        return;
    }
    writer(h).drop_one(number);
}

/// The writer, its log lines set to go through the reactor
#[optimize(size)]
fn writer(h: &mut Host) -> &mut Writer {
    let r = rs(h);
    if r.writer.report.is_none() && !r.writer.started {
        // the thread's log lines: logged in the reactor thread
        let ah = h.reactor.async_handle();
        let rep: Report = std::sync::Arc::new(move |level, text| ah.register_async_callback("ad5x_resume", move |_: &mut Host, _| log::log(level, &text), NOW));
        rs(h).writer.report = Some(rep);
    }
    &mut rs(h).writer
}

// Ad5xResume._remove: the writer's thread removes the file, behind a write
// still under way (which is void) and before any later state; the live
// replay's here
#[optimize(size)]
fn remove(h: &mut Host) {
    let r = rs(h);
    r.saved = None;
    r.on_file = None;
    r.running = false;
    r.blocked.clear();
    r.taken.clear();
    r.lifted = None;
    r.paused = None;
    r.map_due = None;
    r.left_out = None;
    r.lifting = false;
    let path = r.state_file.clone();
    if crate::live::replay::active() {
        r.writer.shared.0.lock().unwrap().held.clear();
        let _ = std::fs::remove_file(&path);
        return;
    }
    writer(h).remove(path);
}

// Ad5xResume._disconnect: exit or restart, the reactor has stopped
#[optimize(size)]
fn disconnect(h: &mut Host) {
    // What moved since the last look: the next start can't tell
    if let Err(e) = at_exit(h).and_then(|()| watch_z(h)) {
        log::exception("ad5x_resume: Z at exit", e.ty, &e.msg);
    }
    let r = rs(h);
    r.writer.stop(&r.state_file, FLUSH_TIMEOUT);
}

// Ad5xResume._at_exit: a RESTART between two lines of a print: its moves are
// done and the nozzle rests, on the layer or above it
#[optimize(size)]
fn at_exit(h: &mut Host) -> R<()> {
    let down = h.printer.in_shutdown_state;
    let r = rs(h);
    if !r.running || r.on_file.as_ref().is_none_or(refuses) || r.z_homed || !matches!(r.last_state.as_deref(), Some("printing" | "paused")) || r.paused.is_some() || down {
        return Ok(());
    }
    let z = position(h)[2];
    if !at_rest(h) || !z_known(h, z) {
        return Ok(());
    }
    let now = h.monotonic();
    release(h, now);
    ends_here(h)?;
    let r = rs(h);
    r.lifting = false;
    r.blocked.clear();
    Ok(())
}

// Ad5xResume._ends_here: no line moves the nozzle any more: the state goes on
// file with the Z it comes to rest at, once it does (watch_z)
#[optimize(size)]
fn ends_here(h: &mut Host) -> R<()> {
    let pos = position(h);
    let Some(st) = rs(h).on_file.clone() else { return Ok(()) };
    let far = (pos[2] - state_z(&st)?).abs() >= MESH_STEP;
    let r = rs(h);
    if far || r.lifting {
        if !r.lifting && r.blocked.is_empty() {
            submit_state(h, with_blocked(&st, LIFT_MOVED));
        }
        rs(h).on_file = Some(with_pos(&st, pos));
    }
    rs(h).ended_up = true;
    Ok(())
}

// ---- has Z moved? ----

// Ad5xResume._z_position: each Z motor's step count in mm (_z_steppers:
// the kinematics' with is_active_axis('z'), the Z rail's as in z_tilt).
// Klipper keeps it through homing, FORCE_MOVE and SET_KINEMATIC_POSITION
#[optimize(size)]
fn z_position(h: &Host) -> Vec<f64> {
    let w = h.w.borrow();
    let zs = h.rails.get(2).map(|r| r.steppers.as_slice()).unwrap_or_default();
    zs.iter().map(|&s| w.steppers[s].get_mcu_position(None) as f64 * w.steppers[s].step_dist).collect()
}

// Ad5xResume._z_offset: each Z motor's position less the one Klipper has
// for it: the same until Z is homed, set, or moved behind its back
#[optimize(size)]
fn z_offset(h: &Host) -> Vec<f64> {
    let w = h.w.borrow();
    let zs = h.rails.get(2).map(|r| r.steppers.as_slice()).unwrap_or_default();
    zs.iter().map(|&s| w.steppers[s].get_mcu_position(None) as f64 * w.steppers[s].step_dist - w.steppers[s].get_commanded_position()).collect()
}

// Ad5xResume._z_known: the steps say what Klipper says, the nozzle is at Z z
#[optimize(size)]
fn z_known(h: &mut Host, z: f64) -> bool {
    let now = z_offset(h);
    let old = &rs(h).z_offsets;
    if now.is_empty() || now.len() != old.len() || !now.iter().zip(old).all(|(n, o)| (n - o).abs() <= Z_MOVED) {
        return false;
    }
    let w = h.w.borrow();
    h.rails[2].steppers.iter().all(|&s| (w.steppers[s].get_commanded_position() - z).abs() <= Z_MOVED)
}

// Ad5xResume._z_moves: the steps under way are far from where Klipper will
// have Z: down and up again between two looks, which its Z alone doesn't show
#[optimize(size)]
fn z_moves(h: &Host) -> bool {
    let z = h.mh.th.commanded_pos[2];
    let w = h.w.borrow();
    let zs = h.rails.get(2).map(|r| r.steppers.as_slice()).unwrap_or_default();
    zs.iter().any(|&s| (w.steppers[s].get_commanded_position() - z).abs() > Z_MOVED_PRINT)
}

// Each axis' (first) motor's step count in mm, and the one Klipper has
#[optimize(size)]
fn motors(h: &Host) -> Option<([f64; 3], [f64; 3])> {
    let w = h.w.borrow();
    let mut out = ([0.; 3], [0.; 3]);
    for i in 0..3 {
        let s = &w.steppers[*h.rails.get(i)?.steppers.first()?];
        out.0[i] = s.get_mcu_position(None) as f64 * s.step_dist;
        out.1[i] = s.get_commanded_position();
    }
    Some(out)
}

// Ad5xResume._xy_here: the nozzle is where the state on file has it, or
// stood when the power went
#[optimize(size)]
fn xy_here(h: &mut Host) {
    let m = motors(h).map(|m| m.0);
    rs(h).xy_base = m;
}

// Ad5xResume._stopped_at: X and Y of the nozzle at xy_here(), once X and Y
// are homed: from where it is now back by the steps made since. None: not on
// the bed
#[optimize(size)]
fn stopped_at(h: &mut Host) -> R<Option<(f64, f64)>> {
    let (Some(base), Some((now, cmd))) = (rs(h).xy_base, motors(h)) else { return Ok(None) };
    let pos = h.mh.th.kin.calc_position(std::array::from_fn(|i| cmd[i] + base[i] - now[i]));
    // (the machine's range: the status has the safe area for jogs, without
    // the cutter and the purge box)
    let (low, high) = (h.mh.th.kin.axes_min(), h.mh.th.kin.axes_max());
    for i in 0..2 {
        if !(low[i] - XY_OFF <= pos[i] && pos[i] <= high[i] + XY_OFF) {
            return Ok(None);
        }
    }
    Ok(Some((pos[0], pos[1])))
}

// Ad5xResume._z_here: the print stopped, or goes on, where Z is now
#[optimize(size)]
fn z_here(h: &mut Host, limit: f64) {
    let base = z_position(h);
    let r = rs(h);
    r.z_base = base;
    r.z_limit = limit;
    r.z_homed = false;
    r.z_lifted = 0.;
}

// Ad5xResume._z_moved: max((n - b ...), key=abs), the first of the largest
#[optimize(size)]
fn z_moved(h: &mut Host) -> f64 {
    let now = z_position(h);
    let base = &rs(h).z_base;
    if base.is_empty() || now.len() != base.len() {
        return 0.;
    }
    let mut best = now[0] - base[0];
    for (n, b) in now.iter().zip(base).skip(1) {
        if (n - b).abs() > best.abs() {
            best = n - b;
        }
    }
    best
}

// Ad5xResume._home_begin: homing:home_rails_begin, its args the rails'
// indices (homing.rs); the Z rail is 2
#[optimize(size)]
fn home_begin(h: &mut Host, args: &[kiln_config::printer::EventArg]) -> R<()> {
    use kiln_config::printer::EventArg;
    if h.pkg_r.resume.is_none() || !args.iter().any(|a| matches!(a, EventArg::Val(kiln_config::PyVal::Int(2)))) {
        return Ok(());
    }
    rs(h).z_homed = true;
    // A power cut from here on finds it in the file
    watch_z(h)
}

/// dict(st, blocked=why): the key kept in its place
#[optimize(size)]
fn with_blocked(st: &PyVal, why: &str) -> PyVal {
    let PyVal::Dict(d) = st else { return st.clone() };
    let mut d = d.clone();
    let v = PyVal::str(why);
    match d.iter_mut().find(|(k, _)| matches!(k, PyVal::Str(s) if s == "blocked")) {
        Some(e) => e.1 = v,
        None => d.push((PyVal::str("blocked"), v)),
    }
    PyVal::Dict(d)
}

// Ad5xResume._watch_z: whether the print in the state file can still be
// continued: blocked, the file and one console line when that changes
#[optimize(size)]
fn watch_z(h: &mut Host) -> R<()> {
    let r = rs(h);
    if r.moves {
        return Ok(());
    }
    let Some(mut st) = r.on_file.clone() else { return Ok(()) };
    if truthy(get_or(&st, "blocked", &PyVal::None)?) && !r.blocked.is_empty() {
        // (blocked in an earlier session: for good)
        return Ok(());
    }
    let r = rs(h);
    let ended = r.ended_up && !r.z_homed;
    if (r.lifting && r.running && !r.z_homed || ended) && !at_rest(h) {
        // (the file refuses)
        return Ok(());
    }
    let pos = position(h);
    if ended && !h.printer.in_shutdown_state && z_known(h, pos[2]) {
        // Where the print's last moves have left the nozzle
        st = with_pos(&st, pos);
        rs(h).on_file = Some(st.clone());
        z_here(h, Z_MOVED);
    }
    let moved = z_moved(h) - rs(h).z_lifted;
    let left = rs(h).paused.is_some() && pause_left(h)?;
    let down = h.printer.in_shutdown_state;
    let r = rs(h);
    let why = if r.z_homed {
        "Z was homed after it stopped".to_string()
    } else if moved.abs() > r.z_limit {
        // (the moves a shutdown cut off, the pause's own lift, the IFS
        // module's in it: nobody else moved it)
        if down || r.running && (r.paused.is_none() || r.ifs_moved) {
            LIFT_MOVED.to_string()
        } else {
            format!("Z moved {} mm after it stopped", py::fmt_f(moved, 2))
        }
    } else if left {
        // (queued: the nozzle is on its way)
        PAUSE_MOVED.to_string()
    } else {
        String::new()
    };
    if why.is_empty() && (!r.blocked.is_empty() || r.ended_up) {
        // Z is back, or only on its way through there (a shutdown cut the
        // moves off: nobody knows where)
        if !h.printer.in_shutdown_state && at_rest(h) {
            let r = rs(h);
            r.blocked.clear();
            r.ended_up = false;
            submit_state(h, st);
        }
        return Ok(());
    }
    r.ended_up = false;
    if why.is_empty() == r.blocked.is_empty() {
        return Ok(());
    }
    r.blocked = why.clone();
    let quiet = r.resuming || matches!(r.last_state.as_deref(), Some("printing" | "paused"));
    submit_state(h, with_blocked(&st, &why));
    if !quiet {
        let text = blocked_text(&st, &why)?;
        h.respond_info(&text, true);
    }
    Ok(())
}

// Ad5xResume._rests: no move is queued or under way
#[optimize(size)]
fn at_rest(h: &mut Host) -> bool {
    let now = h.monotonic();
    let th = &h.mh.th;
    h.printer.in_shutdown_state || th.mcu.is_fileoutput() || th.lookahead.queue.is_empty() && th.print_time <= th.mcu.estimated_print_time(now)
}

// Ad5xResume._blocked_text
#[optimize(size)]
fn blocked_text(st: &PyVal, why: &str) -> R<String> {
    Ok(format!(
        "Interrupted print: {} can't be continued any more: {why}, so the nozzle's height over the print is lost. CLEAR_INTERRUPTED forgets it.",
        basename(getk(st, "file")?)?
    ))
}

// ---- recording ----

// Ad5xResume._ready
#[optimize(size)]
fn ready(h: &mut Host) -> R<()> {
    let saved = load_state(h, true)?;
    let r = rs(h);
    r.saved = saved.clone();
    r.on_file = saved.clone();
    z_here(h, Z_MOVED);
    xy_here(h);
    let old = match &saved {
        Some(s) => get_or(s, "strand_cut", &PyVal::None)?.clone(),
        None => PyVal::None,
    };
    let cut = match strand(h).0 {
        0 => old.clone(),
        n => PyVal::Int(n.into()),
    };
    rs(h).strand_cut = truthy(&cut);
    let saved = match saved {
        Some(s) if truthy(&cut) && !old.py_eq(&cut) => {
            let s = with_cut(&s, &cut);
            let r = rs(h);
            r.saved = Some(s.clone());
            r.on_file = Some(s.clone());
            submit_state(h, s.clone());
            Some(s)
        }
        s => s,
    };
    if let Some(s) = &saved {
        // str(saved.get('blocked') or "")
        let b = get_or(s, "blocked", &PyVal::None)?;
        if truthy(b) {
            let why = pyval::str_of(b);
            let text = blocked_text(s, &why)?;
            rs(h).blocked = why;
            h.respond_info(&text, true);
        }
    }
    if let Some(s) = saved.filter(|_| rs(h).blocked.is_empty()) {
        let name = basename(getk(&s, "file")?)?;
        let zv = idx(getk(&s, "gcode_position")?, 2)?.clone();
        let tv = getk(&s, "time")?;
        // time.strftime(..., time.localtime(t)); a replay's is fixed
        let when = match crate::live::replay::wall_time() {
            Some(_) => super::ad5x_soak::strftime_fixed(false),
            None => {
                let t = match tv {
                    PyVal::None => super::ad5x_soak::wall_now(),
                    v @ (PyVal::Float(_) | PyVal::Int(_) | PyVal::Bool(_) | PyVal::BigInt(_)) => num(v, "-")?,
                    v => return exc("TypeError", format!("'{}' object cannot be interpreted as an integer", tname(v))),
                };
                super::ad5x_soak::strftime_local(t, false).map_err(|e| {
                    let (ty, m) = e.split_once(": ").unwrap();
                    PyExc::new(if ty == "OverflowError" { "OverflowError" } else { "OSError" }, m)
                })?
            }
        };
        let z = pct_f(&zv, 2)?;
        h.respond_info(
            &format!("Interrupted print: {name} at Z {z} ({when}). RESUME_INTERRUPTED CONFIRM=1 continues it, CLEAR_INTERRUPTED forgets it."),
            true,
        );
    }
    let t = h.reactor.register_timer("_tick", Rc::new(tick), NOW);
    let release = h.reactor.register_timer("_release", Rc::new(release), NEVER);
    let lift = h.reactor.register_timer("_watch_down", Rc::new(watch_down), NEVER);
    // _mark's planned(print_time)
    let (marks, reactor, rt) = (rs(h).marks.clone(), h.reactor.clone(), release.clone());
    h.mh.th.lookahead_hooks.push(Box::new(move |id, print_time| {
        let mut m = marks.borrow_mut();
        let Some(k) = m.iter().position(|(i, _)| *i == id) else { return false };
        m.remove(k).1.set(Some(print_time));
        reactor.update_timer(&rt, NOW);
        true
    }));
    let live = h.vsd.is_some() && !h.mh.th.mcu.is_fileoutput();
    let r = rs(h);
    r.timer = Some(t);
    r.release_timer = Some(release);
    r.lift_timer = Some(lift);
    r.watch_lines = live;
    Ok(())
}

// ad5x_resume.print_move: (E, has a value) of a G0-G3 line that moves in X
// or Y with an E, as slicers write it
#[optimize(size)]
fn print_move(line: &str) -> Option<f64> {
    let code = line.split(';').next().unwrap_or("");
    if !code.contains('E') {
        return None;
    }
    let (e, xy) = spaced(code).filter(|m| m.0.is_some()).or_else(|| glued(code))?;
    e.filter(|_| xy)
}

// (E, X or Y moves) of a line with a space before each word
#[optimize(size)]
fn spaced(code: &str) -> Option<(Option<f64>, bool)> {
    let mut words = code.split(kiln_py::is_space).filter(|w| !w.is_empty());
    if !matches!(words.next(), Some("G1" | "G0" | "G2" | "G3")) {
        return None;
    }
    let (mut e, mut xy) = (None, false);
    for w in words {
        let c = w.chars().next().unwrap();
        let v = kiln_py::parse_float(&w[c.len_utf8()..]).ok()?;
        match c {
            'E' => e = Some(v),
            'X' | 'Y' => xy = true,
            _ => {}
        }
    }
    Some((e, xy))
}

// GLUED: ... without (all its) spaces, "G1X10Y5E.3": Klipper reads it too
#[optimize(size)]
fn glued(code: &str) -> Option<(Option<f64>, bool)> {
    let code = code.trim_matches(kiln_py::is_space);
    if !matches!(code.get(..2), Some("G1" | "G0" | "G2" | "G3")) {
        return None;
    }
    let (mut e, mut xy) = (None, false);
    let mut rest = code[2..].trim_start_matches(kiln_py::is_space);
    while let Some(c) = rest.chars().next() {
        if !c.is_ascii_uppercase() {
            return None;
        }
        let word = &rest[1..];
        let len = word.find(|c: char| c.is_ascii_uppercase() || kiln_py::is_space(c)).unwrap_or(word.len());
        let digits = word[..len].strip_prefix(['-', '+']).unwrap_or(&word[..len]);
        // (digits with one point at most: no exponent, no "_")
        if !digits.bytes().all(|b| b.is_ascii_digit() || b == b'.') {
            return None;
        }
        let v = kiln_py::parse_float(&word[..len]).ok()?;
        match c {
            'E' => e = Some(v),
            'X' | 'Y' => xy = true,
            _ => {}
        }
        rest = word[len..].trim_start_matches(kiln_py::is_space);
    }
    Some((e, xy))
}

/// _watch_lines, after a line of the file has run: a move of Z itself has
/// left Z here
#[optimize(size)]
pub fn after_line(h: &mut Host) {
    let gz = h.mh.gm.last_position[2];
    if let Some(r) = h.pkg_r.resume.as_mut().filter(|r| r.watch_lines) {
        r.line_z.get_or_insert(gz);
    }
}

/// Ad5xResume._before_line for a line of the file, from the SD reader
/// (_watch_lines): nearly all lines end at the first return
#[optimize(size)]
pub fn before_line(h: &mut Host, line: &str) {
    let Some(r) = h.pkg_r.resume.as_ref().filter(|r| r.watch_lines) else { return };
    let z = h.mh.gm.homing_position[2];
    if r.layer.is_none() || r.line_offset.as_ref().is_none_or(|o| o.0 != z) {
        let at = Some((z, saved_offset(h)));
        rs(h).line_offset = at;
    }
    let r = h.pkg_r.resume.as_ref().unwrap();
    if r.map_due.is_some()
        && let Err(e) = restore_map(h)
    {
        log::error("ad5x_resume");
        log::error(&e.text());
        return;
    }
    let gz = h.mh.gm.last_position[2];
    if moved_on(h, gz) {
        outdate(h);
    }
    let r = h.pkg_r.resume.as_ref().unwrap();
    let tz = h.mh.th.commanded_pos[2];
    let (layer, saved_at) = (r.layer, r.saved_at);
    let new = layer.is_none_or(|l| (gz - l.0).abs() >= MIN_LAYER);
    let same = !new && (layer.is_some_and(|l| (tz - l.1).abs() < MESH_STEP) || saved_at.is_some_and(|at| h.monotonic() - at < MESH_EVERY));
    let r = h.pkg_r.resume.as_mut().unwrap();
    let has_z = line.contains('Z');
    if has_z && line.trim_start().starts_with(['G', 'g']) {
        r.line_z = None;
        if layer.is_none() {
            leaves_start(h);
        }
    } else if same || r.line_z.is_none_or(|z| gz - z < MESH_STEP) {
        // (a macro's lift stays one until then)
        r.line_z = Some(gz);
    }
    let r = h.pkg_r.resume.as_ref().unwrap();
    let tool = layer.is_some() && line.starts_with(['T', 't']);
    if same && !r.want && !has_z && r.leave.is_none() && r.reads && !tool {
        return;
    }
    let seen = match tool.then(|| tool_seen(h, line)) {
        Some(Ok(false)) | None => line_seen(h, line, (gz, tz), (new, same), has_z),
        Some(v) => v.map(|_| ()),
    };
    if let Err(e) = seen {
        // logging.exception("ad5x_resume")
        log::error("ad5x_resume");
        log::error(&e.text());
    }
}

// Ad5xResume._leaves_start: the file moves Z before its first line that prints:
// a state from where the print's start left the nozzle doesn't fit any more
#[optimize(size)]
fn leaves_start(h: &mut Host) {
    let r = rs(h);
    if let Some(t) = r.taken.last() {
        r.before_lift = t.0;
    }
    if r.running
        && !r.lifting
        && r.blocked.is_empty()
        && r.lifted.is_none()
        && r.paused.is_none()
        && let Some(st) = r.on_file.clone()
    {
        offer(h, st);
    }
}

// _before_line at a T line: everything before the colour change is printed, a
// print continued after it must not print that again in the new colour. False:
// it changes nothing
#[optimize(size)]
fn tool_seen(h: &mut Host, line: &str) -> R<bool> {
    if is_up(h) || !changes(h, line) {
        return Ok(false);
    }
    let now = h.monotonic();
    let m = mark(h);
    take(h, now, m)?;
    let r = rs(h);
    if let Some(t) = r.taken.last() {
        // (the change lifts the nozzle)
        r.before_lift = t.0;
    }
    r.want = true;
    r.leave = None;
    Ok(true)
}

// Ad5xResume._e
#[optimize(size)]
fn raw_e(h: &Host) -> f64 {
    let gm = &h.mh.gm;
    gm.last_position[gm.axis_map.iter().find(|(a, _)| a == "E").map_or(3, |a| a.1)]
}

// Ad5xResume._moved_on: the file prints in lines that aren't understood
// (macros) and has gone from the height of the state on file to gz: what is
// printed since isn't known, and a resume there would go down into it
#[optimize(size)]
fn moved_on(h: &mut Host, gz: f64) -> bool {
    let e = raw_e(h);
    let r = rs(h);
    if r.reads || !r.running || !r.first_e.is_some_and(|first| e > first + 0.01) {
        return false;
    }
    r.on_file.as_ref().is_some_and(|st| !refuses(st) && off_by(st, gz).is_ok_and(|off| off >= MIN_LAYER))
}

// Ad5xResume._outdate: the state on file is refused for good, until the next
// one
#[optimize(size)]
fn outdate(h: &mut Host) {
    if let Some((_, _, number)) = rs(h).lifted.take() {
        drop_one(h, number);
    }
    prepare(h, None);
    let r = rs(h);
    r.rise = None;
    r.paused = None;
    r.lifting = false;
    r.blocked = OLD_PLACE.to_string();
    if let Some(st) = r.on_file.take() {
        let st = with_blocked(&st, OLD_PLACE);
        r.on_file = Some(st.clone());
        submit_state(h, st);
    }
}

// Ad5xResume._changes: line is a tool change of the IFS to a slot that isn't
// loaded
#[optimize(size)]
fn changes(h: &mut Host, line: &str) -> bool {
    let tool = line[1..].split(';').next().unwrap_or("").trim();
    if h.pkg_i.ifs.is_none() || !tool.bytes().all(|c| c.is_ascii_digit()) {
        return false;
    }
    let ifs = super::ifs::state::ifs(h);
    tool.parse::<usize>().ok().and_then(|t| ifs.tool_map.get(t)).is_some_and(|&s| s != ifs.channel)
}

// _before_line past its first return
#[optimize(size)]
fn line_seen(h: &mut Host, line: &str, z: (f64, f64), (new, same): (bool, bool), has_z: bool) -> R<()> {
    if has_z {
        let r = rs(h);
        r.stays_up = None;
        r.z_line = true;
    }
    let prints = match print_move(line) {
        None => false,
        Some(v) => {
            let gm = &h.mh.gm;
            // (relative: a wipe pulls filament back)
            let e = if gm.absolute_coord && gm.allow_absolute_extrude { gcode_e(h)? } else { 0. };
            v > e
        }
    };
    if !prints {
        if has_z && rs(h).leave.is_none() {
            let m = mark(h);
            rs(h).leave = Some(m);
        }
        return Ok(());
    }
    let r = rs(h);
    r.reads = true;
    r.line_z = Some(z.0);
    // It isn't on its way there yet, or (layer 1) it comes from wherever the
    // print's start or a command after it left it
    let away = r.layer.is_none() || r.lifting || !r.blocked.is_empty() || r.lifted.is_some() || r.paused.is_some();
    let leave = r.leave.take().filter(|_| !away);
    // (lifted: the file has the Z of up there, this line is on the layer)
    if same && !rs(h).want && rs(h).lifted.is_none() {
        return Ok(());
    }
    let now = h.monotonic();
    // (a vase, Z in the lines that print: one a second, evenly)
    let n = if has_z { 1 } else { TAKES };
    if new && rs(h).take_times[TAKES - n].is_some_and(|last| now - last < n as f64) {
        // (the next line sees the same)
        return Ok(());
    }
    let m = match leave {
        Some(m) => m,
        None => mark(h),
    };
    if take(h, now, m)? {
        let r = rs(h);
        r.layer = Some(z);
        if new {
            r.take_times.rotate_left(1);
            r.take_times[TAKES - 1] = Some(now);
        }
    }
    Ok(())
}

// gm['gcode_position'][gm.get('axis_map', {}).get('E', 3)]
#[optimize(size)]
fn gcode_e(h: &mut Host) -> R<f64> {
    let gm = status(h, "gcode_move", 0.)?.unwrap();
    let i = match dict_get_str(&gm, "axis_map") {
        Some(PyVal::Dict(m)) => match dict_get_str(m, "E") {
            Some(PyVal::Int(i)) => *i as usize,
            _ => 3,
        },
        _ => 3,
    };
    num(idx(key(&gm, "gcode_position")?, i)?, "-")
}

// Ad5xResume._mark (not th.register_lookahead_callback: it would restart
// the print time when nothing is queued)
#[optimize(size)]
fn mark(h: &mut Host) -> Mark {
    let m = Mark::default();
    let id = super::pkg_o::next_cb_id(h);
    match h.mh.th.lookahead.get_last() {
        None => m.set(Some(h.mh.th.print_time)),
        Some(mv) => {
            mv.timing_callbacks.push(id);
            rs(h).marks.borrow_mut().push((id, m.clone()));
        }
    }
    m
}

// Ad5xResume._take: the state now, to go on file when the nozzle is at the
// mark
#[optimize(size)]
fn take(h: &mut Host, now: f64, m: Mark) -> R<bool> {
    let Some(st) = snapshot(h, now)? else { return Ok(false) };
    let pos = h.vsd.as_ref().map(|v| v.file_position);
    let number = submit_held(h, st.clone());
    let e = raw_e(h);
    let r = rs(h);
    r.first_e.get_or_insert(e);
    r.last_pos = pos;
    r.saved_at = Some(now);
    r.want = false;
    r.taken.push((number, st, m));
    let t = r.release_timer.clone();
    if let Some(t) = t {
        h.reactor.update_timer(&t, NOW);
    }
    Ok(true)
}

// Ad5xResume._forget_taken
#[optimize(size)]
fn forget_taken(h: &mut Host) {
    let r = rs(h);
    r.taken.clear();
    r.layer = None;
    r.leave = None;
    r.stays_up = None;
    r.lifted = None;
    r.paused = None;
    r.line_z = None;
    r.lifting = false;
    r.want = false;
    r.ended_up = false;
    r.reads = false;
    r.first_e = None;
}

// Ad5xResume._release: the states whose moves are carried out: the newest
// one goes on file
#[optimize(size)]
fn release(h: &mut Host, eventtime: f64) -> f64 {
    if rs(h).taken.is_empty() {
        return NEVER;
    }
    let state = ps_state(h, eventtime);
    if (state != "printing" && state != "paused") || h.printer.in_shutdown_state {
        // Ended some other way (error, shutdown): the moves queued before a
        // taken state may not have run; keep the last written one
        forget_taken(h);
        drop_held(h);
        return NEVER;
    }
    let print_time = h.mh.th.mcu.estimated_print_time(eventtime);
    let r = rs(h);
    if let Some(i) = r.taken.iter().rposition(|t| t.2.get().is_some_and(|m| m <= print_time)) {
        let mut done: Vec<_> = r.taken.drain(..=i).collect();
        let lifted = r.lifted.take();
        r.paused = None;
        r.ended_up = false;
        // this print's file replaces an older one
        r.saved = None;
        r.running = true;
        let last = done.last().map_or(0, |t| t.0);
        if is_up(h) || last <= rs(h).before_lift {
            // (the lift is queued already)
            for t in &done {
                drop_one(h, t.0);
            }
            if let Some((_, _, number)) = lifted {
                drop_one(h, number);
            }
            offer(h, done.pop().unwrap().1);
        } else {
            let (number, st, _) = done.pop().unwrap();
            let r = rs(h);
            r.on_file = Some(st);
            r.blocked.clear();
            r.lifting = false;
            release_held(h, number);
        }
        if !rs(h).looking {
            // The print's first state: a lift can follow before _tick's next
            // look (1 s, 10 s as a print starts) has lift_timer run
            rs(h).last_state = Some(state);
            look(h);
        }
        let gz = h.mh.gm.last_position[2];
        if moved_on(h, gz) {
            // (queued: the nozzle leaves in a moment)
            outdate(h);
        }
    }
    let left = rs(h).taken.iter().filter_map(|t| t.2.get()).map(|m| m - print_time);
    match left.reduce(py::min2) {
        None => NEVER,
        Some(l) => eventtime + py::max2(0.001, l),
    }
}

/// st with the toolhead's Z z
#[optimize(size)]
fn with_pos(st: &PyVal, pos: [f64; 3]) -> PyVal {
    let mut st = st.clone();
    if let PyVal::Dict(d) = &mut st
        && let Some(e) = d.iter_mut().find(|(k, _)| matches!(k, PyVal::Str(s) if s == "toolhead_position"))
    {
        e.1 = PyVal::List(pos.iter().map(|v| PyVal::Float(*v)).collect());
    }
    st
}

/// toolhead.get_position()[:3]
#[optimize(size)]
fn position(h: &Host) -> [f64; 3] {
    let p = &h.mh.th.commanded_pos;
    [p[0], p[1], p[2]]
}

/// on_file's toolhead_position[2]
#[optimize(size)]
fn file_z(h: &mut Host) -> R<f64> {
    match &rs(h).on_file {
        Some(st) => state_z(st),
        None => exc("TypeError", "'NoneType' object is not subscriptable"),
    }
}

#[optimize(size)]
fn state_z(st: &PyVal) -> R<f64> {
    num(idx(getk(st, "toolhead_position")?, 2)?, "-")
}

// ---- the height on file ----
// The file offers a height only while the nozzle is known to be at it: the
// moves that brought it there are carried out and none that leaves is queued.
// Whoever finds that this may have changed calls offer() and the file
// refuses; it offers again from watch_up, watch_lift, watch_pause and release,
// each at a mark, or from watch_z with no move left. A refusal overtakes an
// offer still being written (void).

// Ad5xResume._offer: st goes on file once the nozzle is at its Z (or with the
// Z it rests at above it); until then the file refuses
#[optimize(size)]
fn offer(h: &mut Host, st: PyVal) {
    let r = rs(h);
    let refuses = r.lifting || !r.blocked.is_empty();
    r.on_file = Some(st.clone());
    r.blocked.clear();
    r.lifting = true;
    r.rise = None;
    r.want = r.layer.is_some();
    if !refuses {
        submit_state(h, with_blocked(&st, LIFT_MOVED));
    }
    look(h);
}

// Ad5xResume._up: Z is higher than the file's last line left it: a macro's
// lift
#[optimize(size)]
fn is_up(h: &mut Host) -> bool {
    let gz = h.mh.gm.last_position[2];
    rs(h).line_z.is_some_and(|z| gz - z >= MESH_STEP)
}

// Ad5xResume._above: the G-code Z gz isn't the layer's, or not that of st: a Z
// hop of the file, or a macro that ended somewhere else (st of a tool change
// can be in a hop itself)
#[optimize(size)]
fn above(layer: Option<(f64, f64)>, st: &PyVal, gz: f64) -> R<bool> {
    if layer.is_some_and(|l| (gz - l.0).abs() >= MESH_STEP) {
        return Ok(true);
    }
    Ok(off_by(st, gz)? >= MESH_STEP)
}

/// how far the G-code Z gz is from that of st
#[optimize(size)]
fn off_by(st: &PyVal, gz: f64) -> R<f64> {
    let z = num(idx(getk(st, "gcode_position")?, 2)?, "-")?;
    let origin = num(idx(getk(st, "homing_origin")?, 2)?, "-")?;
    Ok((gz - z - origin).abs())
}

// Ad5xResume._hold: as soon as Z leaves gz the file refuses, then st
// (watch_down)
#[optimize(size)]
fn hold(h: &mut Host, gz: f64, st: PyVal) {
    let number = submit_held(h, if refuses(&st) { st.clone() } else { with_blocked(&st, LIFT_MOVED) });
    rs(h).lifted = Some((gz, st, number));
    look(h);
}

// Ad5xResume._look
#[optimize(size)]
fn look(h: &mut Host) {
    let at = h.monotonic() + LIFT_LOOK;
    let r = rs(h);
    r.looking = true;
    if let Some(t) = r.lift_timer.clone() {
        h.reactor.update_timer(&t, at);
    }
}

// Ad5xResume._watch_up: a macro lifts the nozzle (a colour change, a pause)
// or brings it down: the file refuses at once, and has the real Z when that is
// done. (A Z hop is a line of the file: watch_lift)
#[optimize(size)]
fn watch_up(h: &mut Host, eventtime: f64) -> f64 {
    let gz = h.mh.gm.last_position[2];
    let down = h.printer.in_shutdown_state;
    let r = rs(h);
    if !matches!(r.last_state.as_deref(), Some("printing" | "paused")) || !r.running || r.paused.is_some() && r.blocked.is_empty() || down {
        r.looking = false;
        return NEVER;
    }
    let again = eventtime + LIFT_LOOK;
    let up = is_up(h);
    let r = rs(h);
    if !r.blocked.is_empty() || !up && !r.lifting {
        return again;
    }
    let Some(st) = r.on_file.clone() else { return again };
    if !r.lifting {
        offer(h, st.clone());
    }
    let busy = h.pkg_i.ifs.as_ref().is_some_and(|i| i.busy);
    if !busy && h.vsd.as_ref().is_some_and(|v| v.cmd_from_sd) && moved_on(h, gz) {
        // (a macro of the file: a lift, a layer?)
        return again;
    }
    let r = rs(h);
    if up && let Some(t) = r.taken.last() {
        r.before_lift = t.0;
    }
    if !r.taken.is_empty() || r.last_state.as_deref() == Some("paused") {
        // (release, watch_pause have its Z)
        r.rise = None;
        prepare(h, None);
        return again;
    }
    let (pos, reached) = match &r.rise {
        Some((g, pos, m)) if (g - gz).abs() < MIN_LAYER => (*pos, m.get()),
        _ => {
            let pos = position(h);
            let rise = (gz, pos, mark(h));
            let r = rs(h);
            r.rise = Some(rise);
            let st = r.on_file.clone().unwrap_or(st);
            let (st, _) = state_at(rs(h).layer, st, gz, pos, up);
            prepare(h, Some(st));
            return again;
        }
    };
    if reached.is_none_or(|m| m > h.mh.th.mcu.estimated_print_time(eventtime)) {
        return again;
    }
    rs(h).lifting = false;
    let (there, off) = state_at(rs(h).layer, st.clone(), gz, pos, up);
    rs(h).on_file = Some(there.clone());
    prepare(h, Some(there.clone()));
    let ready = rs(h).ready.take();
    if !ready.is_some_and(|(number, _)| release_held(h, number)) {
        submit_state(h, there);
    }
    if off {
        // (not down on the layer)
        hold(h, gz, st);
    }
    again
}

// Ad5xResume._at: st for a nozzle that rests at pos: as it is on its layer
// (false)
#[optimize(size)]
fn state_at(layer: Option<(f64, f64)>, st: PyVal, gz: f64, pos: [f64; 3], up: bool) -> (PyVal, bool) {
    if up || above(layer, &st, gz).unwrap_or(true) { (with_pos(&st, pos), true) } else { (st, false) }
}

// Ad5xResume._prepare: the eMMC's part of the work for st is done while the
// nozzle is still on its way (it goes on file with release())
#[optimize(size)]
fn prepare(h: &mut Host, st: Option<PyVal>) {
    let r = rs(h);
    if let Some((number, old)) = &r.ready
        && !st.as_ref().is_some_and(|st| old.py_eq(st))
    {
        let number = *number;
        r.ready = None;
        drop_one(h, number);
    }
    if let Some(st) = st
        && rs(h).ready.is_none()
    {
        let number = submit_held(h, st.clone());
        rs(h).ready = Some((number, st));
    }
}

// Ad5xResume._watch_lift: the nozzle stays above the layer (a colour
// change): its real Z into the file
#[optimize(size)]
fn watch_lift(h: &mut Host, eventtime: f64) -> R<()> {
    let gz = h.mh.gm.last_position[2];
    let pos = position(h);
    let z = pos[2];
    // (the moves were cut off)
    let down = h.printer.in_shutdown_state;
    let r = rs(h);
    let lifted = r.lifted.is_some();
    let up = !down && r.layer.is_some_and(|l| (gz - l.0).abs() >= MESH_STEP);
    if !up || !r.taken.is_empty() || !r.running || r.lifting || r.on_file.as_ref().is_some_and(refuses) || lifted && (z - file_z(h)?).abs() < Z_SAME {
        rs(h).stays_up = None;
        return Ok(());
    }
    let (reached, at) = match &rs(h).stays_up {
        // (written already: again only where it rests)
        Some((g0, at, m)) if (g0 - gz).abs() < MIN_LAYER && !(lifted && at[2] != z) => (m.get(), *at),
        _ => {
            let m = mark(h);
            rs(h).stays_up = Some((gz, pos, m));
            return Ok(());
        }
    };
    if reached.is_none_or(|m| m > h.mh.th.mcu.estimated_print_time(eventtime)) {
        return Ok(());
    }
    let r = rs(h);
    r.stays_up = None;
    let Some(st) = r.on_file.clone() else { return Ok(()) };
    write_state(h, with_pos(&st, at));
    if !lifted {
        hold(h, gz, st);
    }
    Ok(())
}

// Ad5xResume._watch_down: the way down is queued: the file refuses before
// the nozzle leaves
#[optimize(size)]
fn watch_down(h: &mut Host, eventtime: f64) -> f64 {
    // (a line of the file with a Z too: down and up again between two looks,
    // less than z_moves tells)
    let line = std::mem::take(&mut rs(h).z_line);
    let moves = z_moves(h) || line;
    if moves {
        let r = rs(h);
        r.rise = None;
        r.rests = None;
    }
    let Some((gz, st, number)) = rs(h).lifted.clone() else { return watch_up(h, eventtime) };
    let paused = rs(h).paused.is_some();
    let left = if paused {
        pause_left(h).unwrap_or(true)
    } else {
        (h.mh.gm.last_position[2] - gz).abs() >= MIN_LAYER
    };
    if !moves && !left {
        return eventtime + LIFT_LOOK;
    }
    release_held(h, number);
    let r = rs(h);
    r.lifted = None;
    if paused {
        r.blocked = PAUSE_MOVED.to_string();
    } else {
        r.on_file = Some(st);
        r.lifting = true;
        r.rise = None;
        r.want = r.layer.is_some();
    }
    watch_up(h, eventtime)
}

// Ad5xResume._saved_offset: the Z offset saved for the next print (None:
// none), without a step that this print was continued without
#[optimize(size)]
fn saved_offset(h: &Host) -> PyVal {
    if let Some(l) = &h.pkg_r.resume.as_ref().unwrap().left_out {
        return seq(l).map_or(PyVal::None, |l| l[1].clone());
    }
    match super::ifs::state::saved(h, "zoffset") {
        Some(PyVal::Dict(d)) => match dict_get_str(&d, "z") {
            Some(z) if finite_num(z).unwrap_or(false) => z.clone(),
            _ => PyVal::None,
        },
        _ => PyVal::None,
    }
}

/// {k: v for k, v in st.items() if k not in keys}
#[optimize(size)]
fn without(st: &PyVal, keys: &[&str]) -> PyVal {
    let mut st = st.clone();
    if let PyVal::Dict(d) = &mut st {
        d.retain(|(k, _)| !matches!(k, PyVal::Str(s) if keys.contains(&s.as_str())));
    }
    st
}

/// st[key], None without it
#[optimize(size)]
fn item<'a>(st: &'a PyVal, key: &str) -> Option<&'a PyVal> {
    match st {
        PyVal::Dict(d) => dict_get_str(d, key),
        _ => None,
    }
}

/// st[key][2] = v, on a copy of the list
#[optimize(size)]
fn set_z(st: &mut PyVal, key: &str, v: f64) -> R<()> {
    let mut l = seq(getk(st, key)?)?.to_vec();
    l[2] = PyVal::Float(v);
    if let PyVal::Dict(d) = st {
        dict_set(d, PyVal::str(key), PyVal::List(l));
    }
    Ok(())
}

// Ad5xResume._with_offset: st with the Z offset of now, the nozzle as much
// higher or lower, and with the one from before the pause; None: it has them
#[optimize(size)]
fn with_offset(h: &Host, st: &PyVal) -> R<Option<PyVal>> {
    let r = h.pkg_r.resume.as_ref().unwrap();
    let z = h.mh.gm.homing_position[2];
    let old = origin_z(st)?;
    let was = item(st, "before_pause");
    let before = match (&r.line_offset, was) {
        (Some((z, saved)), _) => PyVal::List(vec![PyVal::Float(*z), saved.clone()]),
        (None, Some(b)) => b.clone(),
        _ => PyVal::List(vec![PyVal::Float(old), PyVal::None]),
    };
    let before = Some(before).filter(|b| idx(b, 0).and_then(|b| num(b, "-")).is_ok_and(|b| b != z));
    let gone = r.left_out.is_none() && item(st, "left_out").is_some();
    let same = match (&before, was) {
        (Some(b), Some(w)) => b.py_eq(w),
        (None, None) => true,
        _ => false,
    };
    if z == old && same && !gone {
        return Ok(None);
    }
    let at = state_z(st)? + (z - old);
    let mut st = without(st, if gone { &["before_pause", "left_out"] } else { &["before_pause"] });
    set_z(&mut st, "homing_origin", z)?;
    set_z(&mut st, "toolhead_position", at)?;
    if let (PyVal::Dict(d), Some(b)) = (&mut st, before) {
        d.push((PyVal::str("before_pause"), b));
    }
    Ok(Some(st))
}

// Ad5xResume._leave_out: st without a Z offset step from the pause that would
// press the nozzle into the lines printed again (STEP_KEPT)
#[optimize(size)]
fn leave_out(h: &mut Host, st: PyVal) -> R<PyVal> {
    let st = without_step(st)?;
    if let Some(l) = item(&st, "left_out") {
        let step = pct_f(idx(l, 0)?, 2)?;
        h.respond_info(
            &format!("RESUME_INTERRUPTED: The Z offset step of {step} mm from the pause was left out, so the nozzle can't press into the print. Set it again while the print runs."),
            true,
        );
    }
    Ok(st)
}

#[optimize(size)]
fn without_step(st: PyVal) -> R<PyVal> {
    let Some(before) = item(&st, "before_pause").cloned() else { return Ok(st) };
    let mut st = without(&st, &["before_pause"]);
    let was = num(idx(&before, 0)?, "-")?;
    let step = origin_z(&st)? - was;
    if step < -STEP_KEPT - 1e-6 {
        // (exactly -0.1 is kept)
        st = without(&st, &["left_out"]);
        set_z(&mut st, "homing_origin", was)?;
        if let PyVal::Dict(d) = &mut st {
            d.push((PyVal::str("left_out"), PyVal::List(vec![PyVal::Float(step), idx(&before, 1)?.clone()])));
        }
    }
    Ok(st)
}

#[optimize(size)]
fn origin_z(st: &PyVal) -> R<f64> {
    num(idx(getk(st, "homing_origin")?, 2)?, "-")
}

// Ad5xResume._z_step: a Z offset step made in the pause, and Z z is where the
// pause left it or as much higher or lower: nothing else has moved it
#[optimize(size)]
fn z_step(h: &mut Host, z: f64) -> R<bool> {
    if rs(h).paused.is_none() {
        return Ok(false);
    }
    let old = origin_z(rs(h).on_file.as_ref().unwrap())?;
    let step = h.mh.gm.homing_position[2] - old;
    let off = z - file_z(h)?;
    Ok(step != 0. && (off.abs() < Z_SAME || (off - step).abs() < Z_SAME))
}

// Ad5xResume._pause_left: Z is on its way from where the pause left it
#[optimize(size)]
fn pause_left(h: &mut Host) -> R<bool> {
    let z = h.mh.th.commanded_pos[2];
    Ok((z - file_z(h)?).abs() > Z_MOVED)
}

// Ad5xResume._watch_pause: the pause's own lift, once its macro is through
// and Z rests: that Z into the file, and Z counts as moved from there on. The
// same for each height the IFS module's load or unload in a pause rests at,
// while it runs and back from it
#[optimize(size)]
fn watch_pause(h: &mut Host, eventtime: f64) -> R<()> {
    let down = h.printer.in_shutdown_state;
    let busy = h.pkg_i.ifs.as_ref().is_some_and(|i| i.busy);
    let r = rs(h);
    let paused = r.paused.is_some();
    r.ifs_moved = paused && (busy || r.ifs_moved);
    let now = position(h);
    let z = now[2];
    let step = z_step(h, z)?;
    let r = rs(h);
    if r.z_homed
        || down
        || !r.taken.is_empty()
        || r.on_file.as_ref().is_some_and(refuses)
        || paused && !step && (!r.blocked.is_empty() && !r.ifs_moved || r.lifted.is_some())
        || h.gcode_mutex.test() && !busy
    {
        rs(h).rests = None;
        return Ok(());
    }
    let (pos, rest) = match &rs(h).rests {
        Some((at, m)) if at[2] == z => (*at, m.get()),
        _ => {
            let m = mark(h);
            let rest = m.get();
            rs(h).rests = Some((now, m));
            (now, rest)
        }
    };
    if rest.is_none_or(|m| m > h.mh.th.mcu.estimated_print_time(eventtime)) || !z_known(h, z) {
        return Ok(());
    }
    if !paused {
        let far = (z - file_z(h)?).abs() >= Z_SAME;
        let r = rs(h);
        let mut write = far || r.lifting || !r.blocked.is_empty();
        r.lifting = false;
        let mut st = match r.lifted.clone() {
            Some((_, st, number)) => {
                drop_one(h, number);
                st
            }
            None => r.on_file.clone().unwrap(),
        };
        if let Some(moved) = with_offset(h, &st)? {
            (st, write) = (moved, true);
        }
        let up = with_pos(&st, pos);
        if write {
            submit_state(h, up.clone());
        }
        let r = rs(h);
        r.paused = Some(st);
        r.on_file = Some(up);
        r.blocked.clear();
        z_here(h, Z_MOVED);
    } else if step || !rs(h).blocked.is_empty() {
        if let Some((_, _, number)) = rs(h).lifted.take() {
            drop_one(h, number);
        }
        let r = rs(h);
        let (layer, st) = (r.paused.clone().unwrap(), r.on_file.clone().unwrap());
        if let Some(moved) = with_offset(h, &layer)? {
            rs(h).paused = Some(moved);
        }
        let up = with_pos(&with_offset(h, &st)?.unwrap_or(st), pos);
        let r = rs(h);
        r.on_file = Some(up.clone());
        r.blocked.clear();
        submit_state(h, up);
        z_here(h, Z_MOVED);
    } else if pause_left(h)? {
        return Ok(());
    }
    let r = rs(h);
    r.rests = None;
    if !busy {
        r.ifs_moved = false;
    }
    let gz = h.mh.gm.last_position[2];
    let st = with_blocked(rs(h).on_file.as_ref().unwrap(), PAUSE_MOVED);
    hold(h, gz, st);
    Ok(())
}

// Ad5xResume._pause_over: the file is printed again: the layer's own state
#[optimize(size)]
fn pause_over(h: &mut Host, st: PyVal) -> R<()> {
    // (the print goes on with the pause's step: it is the print's now)
    let step = item(&st, "before_pause").is_some();
    let st = without(&st, &["before_pause"]);
    let up = file_z(h)?;
    if let Some((_, _, number)) = rs(h).lifted.take() {
        drop_one(h, number);
    }
    let far = (up - state_z(&st)?).abs() >= Z_SAME;
    if far || step || !rs(h).blocked.is_empty() {
        offer(h, st.clone());
    }
    let r = rs(h);
    r.on_file = Some(st);
    r.want = r.layer.is_some();
    Ok(())
}

/// dict(st, ifs=now): the key kept in its place
#[optimize(size)]
fn with_ifs(st: &PyVal, now: &PyVal) -> PyVal {
    let mut st = st.clone();
    if let PyVal::Dict(d) = &mut st
        && let Some(e) = d.iter_mut().find(|(k, _)| matches!(k, PyVal::Str(s) if s == "ifs"))
    {
        e.1 = now.clone();
    }
    st
}

/// dict(st, strand_cut=cut)
#[optimize(size)]
fn with_cut(st: &PyVal, cut: &PyVal) -> PyVal {
    let mut st = st.clone();
    if let PyVal::Dict(d) = &mut st {
        match d.iter_mut().find(|(k, _)| matches!(k, PyVal::Str(s) if s == "strand_cut")) {
            Some(e) => e.1 = cut.clone(),
            None => d.push((PyVal::str("strand_cut"), cut.clone())),
        }
    }
    st
}

// Ad5xResume._whole: st without its cut strand
#[optimize(size)]
fn whole(st: &PyVal) -> PyVal {
    let mut st = st.clone();
    if let PyVal::Dict(d) = &mut st {
        d.retain(|(k, _)| !matches!(k, PyVal::Str(s) if s == "strand_cut"));
    }
    st
}

// Ad5xResume._watch_strand: a slot loaded all the way (or named by the user)
// since the power cut stopped a strand on its way: that is over, in the file
// too
#[optimize(size)]
fn watch_strand(h: &mut Host) -> R<()> {
    let r = rs(h);
    let marked = match &r.on_file {
        Some(st) => truthy(get_or(st, "strand_cut", &PyVal::None)?),
        None => false,
    };
    if r.resuming || r.lifting || !(r.strand_cut || marked) {
        return Ok(());
    }
    let Some(i) = h.pkg_i.ifs.as_ref() else { return Ok(()) };
    if i.channel == 0 || i.busy || i.channel_source == "adopted" || strand(h) != (0, 0, false) || super::ifs::refill::head_empty(h) {
        return Ok(());
    }
    let r = rs(h);
    r.strand_cut = false;
    if !marked {
        return Ok(());
    }
    r.saved = r.saved.as_ref().map(whole);
    r.paused = r.paused.as_ref().map(whole);
    let st = whole(r.on_file.as_ref().unwrap());
    r.on_file = Some(st.clone());
    let why = r.blocked.clone();
    submit_state(h, if why.is_empty() { st } else { with_blocked(&st, &why) });
    if let Some((gz, back, number)) = rs(h).lifted.clone() {
        drop_one(h, number);
        hold(h, gz, whole(&back));
    }
    Ok(())
}

// Ad5xResume._watch_ifs: since the state was taken a tool was sent to
// another slot, or a colour change loaded one
#[optimize(size)]
fn watch_ifs(h: &mut Host, eventtime: f64) -> R<()> {
    let r = rs(h);
    if r.map_due.is_some() || !r.blocked.is_empty() || r.lifting {
        return Ok(());
    }
    let Some(st) = r.on_file.clone() else { return Ok(()) };
    let old = get_or(&st, "ifs", &PyVal::None)?.clone();
    if !truthy(&old) {
        return Ok(());
    }
    let mut now = ifs_state(h, eventtime)?;
    let PyVal::Dict(d) = &mut now else { return Ok(()) };
    if !truthy(&d[0].1) {
        // (in the change)
        d[0].1 = getk(&old, "channel")?.clone();
    }
    if now.py_eq(&old) {
        return Ok(());
    }
    write_state(h, with_ifs(&st, &now));
    let r = rs(h);
    r.paused = r.paused.take().map(|p| with_ifs(&p, &now));
    if let Some((gz, back, number)) = r.lifted.clone() {
        drop_one(h, number);
        hold(h, gz, with_ifs(&back, &now));
    }
    Ok(())
}

// Ad5xResume._ifs_state: the loaded slot and the tool map; None without
// Kiln's IFS module
#[optimize(size)]
fn ifs_state(h: &mut Host, eventtime: f64) -> R<PyVal> {
    if h.pkg_i.ifs.is_none() {
        return Ok(PyVal::None);
    }
    let s = status(h, "ifs", eventtime)?.unwrap();
    let tm = key(&s, "tool_map")?.clone();
    // every tool: range(len(tool_map))
    let n = match &tm {
        PyVal::Dict(d) => d.len(),
        _ => 0,
    };
    let mut tools = Vec::new();
    for t in 0..n {
        tools.push(getk(&tm, &t.to_string())?.clone());
    }
    let channel = super::ifs::state::ifs(h).channel;
    Ok(PyVal::dict(vec![("channel", PyVal::Int(channel as i128)), ("tool_map", PyVal::List(tools))]))
}

// Ad5xResume._tick
#[optimize(size)]
fn tick(h: &mut Host, eventtime: f64) -> f64 {
    if let Err(e) = check(h, eventtime) {
        // logging.exception("ad5x_resume")
        log::error("ad5x_resume");
        log::error(&e.text());
    }
    if !super::live_m::is_live(h) && !crate::live::replay::active() {
        // batch mode: klippy's next tick is 10 s of wall time away
        rs(h).timer = None;
        return NEVER;
    }
    // (check may have waited for the G-code lock)
    let now = h.monotonic();
    let r = rs(h);
    now + if matches!(r.last_state.as_deref(), Some("printing" | "paused")) || r.on_file.is_some() { 1. } else { r.interval }
}

#[optimize(size)]
fn ps_state(h: &mut Host, eventtime: f64) -> String {
    match h.print_stats_status(eventtime) {
        PyVal::Dict(d) => match dict_get_str(&d, "state") {
            Some(PyVal::Str(s)) => s.clone(),
            _ => String::new(),
        },
        _ => String::new(),
    }
}

// Ad5xResume._check
#[optimize(size)]
fn check(h: &mut Host, eventtime: f64) -> R<()> {
    let state = ps_state(h, eventtime);
    let prev = rs(h).last_state.replace(state.clone());
    let going = |s: &str| s == "printing" || s == "paused";
    if prev.as_deref().is_some_and(going) && !going(&state) {
        rs(h).running = false;
        let mut up = rs(h).lifting;
        let r = rs(h);
        if r.on_file.is_some() && r.paused.is_none() && r.blocked.is_empty() && !h.printer.in_shutdown_state {
            ends_here(h)?;
            up = up || rs(h).ended_up;
        }
        forget_taken(h);
        // (watch_z has the word)
        rs(h).ended_up = up;
        drop_held(h);
    }
    if (state == "complete" || state == "cancelled") && prev.as_deref() != Some(state.as_str()) {
        remove(h);
        rs(h).last_pos = None;
        return Ok(());
    }
    watch_strand(h)?;
    if state == "printing" && rs(h).running {
        // Not while a new print starts and the file is an older one's
        if let Some(st) = rs(h).paused.take() {
            pause_over(h, st)?;
        } else if !rs(h).blocked.is_empty() && !rs(h).on_file.as_ref().is_some_and(refuses) {
            // A pause's lift, undone by its RESUME
            let mut st = rs(h).on_file.clone();
            if let Some((_, layer, number)) = rs(h).lifted.take() {
                drop_one(h, number);
                st = Some(layer);
            }
            if let Some(st) = st {
                offer(h, st);
            }
        }
        z_here(h, Z_MOVED_PRINT);
        rs(h).z_offsets = z_offset(h);
        rs(h).xy_base = None;
        rs(h).strand_cut = false;
        watch_lift(h, eventtime)?;
        let r = rs(h);
        if !r.looking {
            r.looking = true;
            if let Some(t) = r.lift_timer.clone() {
                h.reactor.update_timer(&t, NOW);
            }
        }
    } else {
        if state == "paused" && rs(h).running {
            watch_pause(h, eventtime)?;
        }
        watch_z(h)?;
    }
    if going(&state) && rs(h).running {
        watch_ifs(h, eventtime)?;
    }
    if state != "printing" {
        return Ok(());
    }
    let Some(vsd) = h.vsd.as_ref() else { return exc("KeyError", "kiln-host: no virtual_sdcard") };
    if !vsd.is_active() {
        return Ok(());
    }
    let file_position = vsd.file_position;
    let r = rs(h);
    if let Some(at) = r.saved_at
        && eventtime - at < r.interval
    {
        return Ok(());
    }
    if Some(file_position) == r.last_pos {
        return Ok(());
    }
    if r.layer.is_some() {
        // at the next line that prints
        r.want = true;
        return Ok(());
    }
    // Between two lines: the SD reader holds the G-code lock for a whole
    // line, so this waits for the end of the current one
    h.gcode_mutex_lock();
    let taken = take_locked(h);
    h.gcode_mutex_unlock();
    taken
}

// _check's `with self.gcode.get_mutex():` block
#[optimize(size)]
fn take_locked(h: &mut Host) -> R<()> {
    let now = h.monotonic();
    if ps_state(h, now) != "printing" {
        return Ok(());
    }
    let Some(vsd) = h.vsd.as_ref() else { return Ok(()) };
    if !vsd.is_active() || vsd.cmd_from_sd {
        return Ok(());
    }
    let position = Some(vsd.file_position);
    if is_up(h) || position == rs(h).last_pos {
        return Ok(());
    }
    let m = mark(h);
    if take(h, now, m)? {
        // Before layer 1 no line of the file has set it: a lift that follows
        // counts from here
        let gz = h.mh.gm.last_position[2];
        rs(h).line_z = Some(gz);
    }
    Ok(())
}

#[optimize(size)]
fn status(h: &mut Host, name: &str, eventtime: f64) -> R<Option<Vec<(PyVal, PyVal)>>> {
    match h.get_status(name, eventtime) {
        Some(Ok(PyVal::Dict(d))) => Ok(Some(d)),
        Some(Ok(_)) => Ok(None),
        Some(Err(e)) => exc("kiln_host.Unsupported", e),
        None => Ok(None),
    }
}

#[optimize(size)]
fn key<'a>(d: &'a [(PyVal, PyVal)], k: &str) -> R<&'a PyVal> {
    dict_get_str(d, k).map_or_else(|| exc("KeyError", kiln_py::repr_str(k)), Ok)
}

#[optimize(size)]
fn opt_key(d: &[(PyVal, PyVal)], k: &str) -> PyVal {
    dict_get_str(d, k).cloned().unwrap_or(PyVal::None)
}

#[optimize(size)]
fn list_of(v: &PyVal) -> R<PyVal> {
    Ok(PyVal::List(seq(v)?.to_vec()))
}

// Ad5xResume.snapshot
#[optimize(size)]
pub fn snapshot(h: &mut Host, eventtime: f64) -> R<Option<PyVal>> {
    let path = match h.vsd.as_ref().and_then(|v| v.current_file.as_ref()) {
        Some(f) if !f.name.is_empty() => f.name.clone(),
        _ => return Ok(None),
    };
    let gm = status(h, "gcode_move", eventtime)?.unwrap();
    let th = status(h, "toolhead", eventtime)?.unwrap();
    let mut heaters = Vec::new();
    for name in ["extruder", "heater_bed"] {
        if h.printer.has_object(name)
            && let Some(d) = status(h, name, eventtime)?
        {
            heaters.push((PyVal::str(name), key(&d, "target")?.clone()));
        }
    }
    let r = rs(h);
    if heaters.first().is_some_and(|(k, t)| matches!(k, PyVal::Str(s) if s == "extruder") && !truthy(t)) {
        // Turned off by hand in a print (the bed too): a resume needs what it
        // printed with so far
        let st = match r.taken.last() {
            Some(t) => Some(&t.1),
            None => r.on_file.as_ref().filter(|_| r.running),
        };
        if let Some(st) = st
            && let old @ PyVal::Dict(d) = getk(st, "heaters")?
            && truthy(get_or(old, "extruder", &PyVal::None)?)
        {
            heaters = d.clone();
        }
    }
    let mut pa = PyVal::None;
    if h.printer.has_object("extruder")
        && let Some(es) = status(h, "extruder", eventtime)?
    {
        pa = PyVal::List(vec![opt_key(&es, "pressure_advance"), opt_key(&es, "smooth_time")]);
    }
    let fan_name = ["fan_generic fanM106", "fan"].into_iter().find(|n| h.printer.has_object(n));
    let mut mesh = PyVal::None;
    if let Some(bmr) = h.pkg_m2.mesh.clone() {
        let bm = bmr.borrow();
        if let Some(zm) = &bm.z_mesh {
            let pn = match bm.get_status() {
                PyVal::Dict(d) => opt_key(&d, "profile_name"),
                _ => PyVal::None,
            };
            let name = if truthy(&pn) { pn } else { PyVal::str("resume") };
            mesh = PyVal::dict(vec![
                ("name", name),
                ("params", zm.params.to_pyval()),
                ("points", super::bed_mesh::matrix_pyval(&zm.get_probed_matrix())),
            ]);
        }
    }
    let ifs_st = ifs_state(h, eventtime)?;
    let pos = h.mh.th.get_position();
    let axis_max = seq(key(&th, "axis_maximum")?)?.iter().take(3).cloned().collect();
    let fan = match fan_name {
        Some(n) => key(&status(h, n, eventtime)?.unwrap(), "speed")?.clone(),
        None => PyVal::Float(0.),
    };
    let vsd_pos = h.vsd.as_ref().unwrap().file_position;
    let time = crate::live::replay::wall_time().unwrap_or_else(super::ad5x_soak::wall_now);
    let left = rs(h).left_out.clone();
    let mut st = vec![
        ("format", PyVal::Int(FORMAT)),
        ("time", PyVal::Float(time)),
        ("file", PyVal::Str(path)),
        ("position", PyVal::Int(vsd_pos)),
        ("gcode_position", list_of(key(&gm, "gcode_position")?)?),
        // dict(gm['axis_map']) if 'axis_map' in gm else None
        ("axis_map", opt_key(&gm, "axis_map")),
        ("homing_origin", list_of(key(&gm, "homing_origin")?)?),
        ("absolute_coordinates", key(&gm, "absolute_coordinates")?.clone()),
        ("absolute_extrude", key(&gm, "absolute_extrude")?.clone()),
        ("speed_factor", key(&gm, "speed_factor")?.clone()),
        ("extrude_factor", key(&gm, "extrude_factor")?.clone()),
        ("speed", key(&gm, "speed")?.clone()),
        ("toolhead_position", PyVal::floats(&pos[..3])),
        ("axis_maximum", PyVal::List(axis_max)),
        (
            "velocity",
            PyVal::List(vec![
                key(&th, "max_velocity")?.clone(),
                key(&th, "max_accel")?.clone(),
                key(&th, "square_corner_velocity")?.clone(),
                opt_key(&th, "minimum_cruise_ratio"),
            ]),
        ),
        ("heaters", PyVal::Dict(heaters)),
        ("pressure_advance", pa),
        ("fan", fan),
        ("mesh", mesh),
        ("ifs", ifs_st),
    ];
    st.extend(left.map(|l| ("left_out", l)));
    Ok(Some(PyVal::dict(st)))
}

impl Ad5xResume {
    /// get_status()['available']
    #[optimize(size)]
    pub fn available(&self) -> bool {
        self.saved.is_some() && self.blocked.is_empty()
    }
}

// Ad5xResume.get_status
#[optimize(size)]
pub fn get_status(r: &Ad5xResume) -> R<PyVal> {
    // The saved Z offset to count the user's next step from, while a pause's
    // step is left out (ad5x.cfg, SET_GCODE_OFFSET)
    let base = match &r.left_out {
        Some(l) => idx(l, 1)?.clone(),
        None => PyVal::None,
    };
    Ok(match &r.saved {
        None => PyVal::dict(vec![
            ("available", PyVal::Bool(false)),
            ("blocked", PyVal::str("")),
            ("file", PyVal::str("")),
            ("z", PyVal::Float(0.)),
            ("time", PyVal::Float(0.)),
            ("zoffset_base", base),
        ]),
        Some(s) => PyVal::dict(vec![
            ("available", PyVal::Bool(r.blocked.is_empty())),
            ("blocked", PyVal::str(&r.blocked)),
            ("file", PyVal::Str(basename(getk(s, "file")?)?)),
            ("z", idx(getk(s, "gcode_position")?, 2)?.clone()),
            ("time", getk(s, "time")?.clone()),
            ("zoffset_base", base),
        ]),
    })
}

// ---- resuming ----

// Ad5xResume._real_z: where Z is now, tz where the state has it: the same
// print's Klipper still knows it. Else also up by a resume that failed
#[optimize(size)]
fn real_z(h: &mut Host, tz: f64) -> f64 {
    let z = h.mh.th.commanded_pos[2];
    if rs(h).xy_base.is_none() && z_known(h, z) {
        return z;
    }
    tz + rs(h).z_lifted
}

// Ad5xResume._box_front: Y of the purge box's front edge, as ad5x.cfg's
// _KILN_LEAVE_BOX has it; None on a printer without that box
#[optimize(size)]
fn box_front(h: &mut Host) -> R<Option<f64>> {
    let name = "gcode_macro _PURGE_BOX_POS";
    let t = h.monotonic();
    let Some(v) = status(h, name, t)? else { return Ok(None) };
    Ok(Some(220. + num(key(&v, "dy")?, "+")?))
}

// Ad5xResume.resume_script: the G-code that continues saved state st
#[optimize(size)]
pub fn resume_script(h: &mut Host, st: &PyVal, sd_path: &str) -> R<Vec<String>> {
    let (lift_cfg, prime) = {
        let r = rs(h);
        (r.lift, r.prime)
    };
    let f = |v: &PyVal| pct_f(v, 4);
    let tp = unpack(getk(st, "toolhead_position")?, 3)?;
    let (tx, ty, tz) = (&tp[0], &tp[1], &tp[2]);
    // gx, gy, gz = st['gcode_position'][:3]
    let gpv = getk(st, "gcode_position")?;
    let gp = unpack(&PyVal::List(seq(gpv)?.iter().take(3).cloned().collect()), 3)?.to_vec();
    let (gx, gy, gz) = (&gp[0], &gp[1], &gp[2]);
    // ge = st['gcode_position'][e_index(st)]
    let ge = match e_index(st)? {
        PyVal::Int(i) if i >= 0 => idx(gpv, usize::try_from(i).unwrap_or(usize::MAX))?.clone(),
        _ => return exc("kiln_host.Unsupported", "a saved axis_map E that isn't an int >= 0"),
    };
    let ge = &ge;
    let ho = getk(st, "homing_origin")?;
    let ho = seq(ho)?;
    let ho = unpack(&PyVal::List(ho.iter().take(3).cloned().collect()), 3)?.to_vec();
    let (ox, oy, oz) = (&ho[0], &ho[1], &ho[2]);
    let mut maxz = idx(getk(st, "axis_maximum")?, 2)?.clone();
    // The lower of the saved and this config's top of Z (Kiln v1.1.1):
    // min(maxz, toolhead's axis_maximum[2]), the config's when it is less
    // (ad5x_envelope leaves the Z maximum the kinematics')
    let th_z = h.mh.th.kin.axes_max()[2];
    if maxz.num_for_cmp().is_some_and(|m| th_z < m) {
        maxz = PyVal::Float(th_z);
    }
    // max(0., min(self.lift, maxz - tz - 1.))
    let room = num(&PyVal::Float(num(&maxz, "-")? - num(tz, "-")?), "-")? - 1.;
    let lift = py::max2(0., py::min2(lift_cfg, room));
    let zero = PyVal::Float(0.);
    let heaters = getk(st, "heaters")?;
    let bed = get_or(heaters, "heater_bed", &zero)?.clone();
    let nozzle = get_or(heaters, "extruder", &zero)?.clone();
    let mut out: Vec<String> = Vec::new();
    if truthy(&bed) {
        out.push(format!("M190 S{}", f(&bed)?));
    }
    // Z where the print stopped (bed mesh included), X/Y as they were
    let tzf = num(tz, "+")?;
    let az = real_z(h, tzf);
    out.push(format!("SET_KINEMATIC_POSITION X={} Y={} Z={}", f(tx)?, f(ty)?, f4(az)));
    out.push("G90".into());
    out.push("_KILN_RESUME_Z MOVES=1".into());
    let up = py::max2(tzf + lift, az);
    if lift != 0. {
        out.push(format!("G1 Z{} F600", f4(up)));
    }
    // Back off a pressed Y endstop here (_HOME_ZXY would set Z to 0)
    for l in ["QUERY_ENDSTOPS", "_KILN_RESUME_Y_BACKOFF", "G28 X", "G28 Y"] {
        out.push(l.into());
    }
    let none = PyVal::None;
    let mesh = get_or(st, "mesh", &none)?;
    if truthy(mesh) {
        out.push("_KILN_RESUME_MESH".into());
        let top = num(&maxz, "-")? - 1.;
        if up > top {
            // At the top of Z: the mesh would take the way to the resume
            // point past it
            out.push(format!("G1 Z{} F600", f4(py::max2(num(gz, "-")?, top))));
        }
    } else {
        out.push("BED_MESH_CLEAR".into());
    }
    out.push("_KILN_RESUME_Z MOVES=0".into());
    // Klipper's own (ad5x.cfg's wrapper renames it): the print's live
    // offset back, not saved as the print Z offset (Kiln rc5)
    out.push(format!("_SET_GCODE_OFFSET X={} Y={} Z={}", f(ox)?, f(oy)?, f(oz)?));
    let v = getk(st, "velocity")?;
    let mut lim = format!("SET_VELOCITY_LIMIT VELOCITY={} ACCEL={} SQUARE_CORNER_VELOCITY={}", f(idx(v, 0)?)?, f(idx(v, 1)?)?, f(idx(v, 2)?)?);
    let v3 = idx(v, 3)?;
    if !matches!(v3, PyVal::None) {
        lim.push_str(&format!(" MINIMUM_CRUISE_RATIO={}", f(v3)?));
    }
    out.push(lim);
    let pa = get_or(st, "pressure_advance", &none)?;
    if truthy(pa) && !matches!(idx(pa, 0)?, PyVal::None) {
        out.push(format!("SET_PRESSURE_ADVANCE ADVANCE={} SMOOTH_TIME={}", f(idx(pa, 0)?)?, f(idx(pa, 1)?)?));
    }
    if truthy(&nozzle) {
        out.push(format!("M109 S{}", f(&nozzle)?));
    }
    // Above the resume point, prime, then down onto it. A point in the
    // purge box: in front of the box first, then along Y into it, clear of
    // the waste chute lever (Discord report #7)
    out.push("G90".into());
    let mut in_box = None;
    if let Some(front) = box_front(h)? {
        if num(gy, "+")? + num(oy, "+")? > front + 0.5 {
            in_box = Some(front - num(oy, "-")?);
        }
    }
    if let Some(y) = in_box {
        out.push(format!("G1 X{} Y{} F6000", f(gx)?, f4(y)));
        out.push(format!("G1 Y{} F3000", f(gy)?));
    } else {
        out.push(format!("G1 X{} Y{} F6000", f(gx)?, f(gy)?));
    }
    out.push("M83".into());
    out.push(format!("G1 E{} F300", f4(prime)));
    out.push("_KILN_RESUME_Z MOVES=1".into());
    out.push(format!("G1 Z{} F600", f(gz)?));
    out.push("_KILN_RESUME_Z MOVES=0".into());
    if truthy(getk(st, "absolute_extrude")?) {
        out.push("M82".into());
        out.push(format!("G92 E{}", f(ge)?));
    } else {
        out.push("M83".into());
    }
    if !truthy(getk(st, "absolute_coordinates")?) {
        out.push("G91".into());
    }
    out.push(format!("M220 S{}", f4(num(getk(st, "speed_factor")?, "*")? * 100.)));
    out.push(format!("M221 S{}", f4(num(getk(st, "extrude_factor")?, "*")? * 100.)));
    // "%d" % round(fan * 255.)
    let fan = (num(getk(st, "fan")?, "*")? * 255.).round_ties_even();
    out.push(format!("M106 S{}", pct_d(&PyVal::Float(fan))?));
    // mm/min, as gcode_move has it (Kiln dbfa979f: was 60 times that)
    out.push(format!("G1 F{}", f(getk(st, "speed")?)?));
    let rel = relpath(as_str(getk(st, "file")?)?, sd_path);
    // (M23 only finds files at the top of the gcodes folder)
    out.push(format!("_KILN_RESUME_SELECT FILE=\"{rel}\""));
    let none = PyVal::None;
    if let PyVal::List(l) = get_or(st, "layer", &none)?
        && let [total, current] = &l[..]
    {
        // (opening the file cleared it; only a home_all printer saves it)
        out.push(format!("SET_PRINT_STATS_INFO TOTAL_LAYER={} CURRENT_LAYER={}", pct_d(total)?, pct_d(current)?));
    }
    out.push(format!("M26 S{}", pct_d(getk(st, "position")?)?));
    // A PAUSE sent while nothing printed, or a runout's in the heating above
    // (it sends its own before it waits for this script): with the pause
    // still on record no later one would stop this print
    if h.pause.is_some() {
        out.push("CLEAR_PAUSE".into());
    }
    out.push("M24".into());
    // The nozzle-hit guard plugin watches the rest of the print as it did
    // before the power cut (PRINT_START armed it, and isn't run again):
    // armed once M24 has the file running (plugin API 1.19)
    if super::ad5x_nozzle_guard::loaded_and_enabled(h) {
        out.push("NOZZLE_GUARD ARM=1".into());
    }
    Ok(out)
}

#[optimize(size)]
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    h.pkg_r.resume.as_ref()?;
    Some(match name {
        "RESUME_INTERRUPTED" => cmd_resume(h, gcmd),
        "CLEAR_INTERRUPTED" => {
            remove(h);
            h.respond_info("Interrupted print forgotten", true);
            Ok(())
        }
        "_KILN_RESUME_SELECT" => cmd_select(h, gcmd),
        "_KILN_RESUME_MESH" => restore_mesh(h),
        "_KILN_RESUME_Y_BACKOFF" => cmd_backoff(h),
        "_KILN_RESUME_Z" => cmd_resume_z(h, gcmd),
        // the user has set the Z offset again, or another print starts with
        // the saved one
        "_KILN_Z_STEP_SET" => {
            rs(h).left_out = None;
            Ok(())
        }
        _ => return None,
    })
}

// Ad5xResume._refuse_head: refused while the toolhead is empty for certain
// (IFS._head_empty), or holds a strand that isn't known to be through to the
// nozzle; FORCE=1 goes on
#[optimize(size)]
fn refuse_head(h: &mut Host, gcmd: &GCodeCommand, st: &PyVal) -> CResult {
    if h.pkg_i.ifs.is_none() {
        return Ok(());
    }
    // (check_state: None or a dict with an int channel)
    let chan = match getk(st, "ifs").ok().and_then(|i| getk(i, "channel").ok()) {
        Some(PyVal::Int(c)) => *c,
        _ => 0,
    };
    // What the power cut left of a strand on its way, if the toolhead
    // sensor has reported: the slot recorded is only right after that
    super::ifs::strand::settle_strand_open(h)?;
    let check = Check { minval: Some(Num::I(0)), maxval: Some(Num::I(1)), ..Check::NONE };
    let force = gcmd.get_int("FORCE", Some(Some(0)), check)?.unwrap() != 0;
    let (open, tube_left, loose) = strand(h);
    if open != 0 && !force {
        return Err(cerr("RESUME_INTERRUPTED: the toolhead's filament sensor hasn't reported yet, wait a few seconds and send it again"));
    }
    let empty = super::ifs::refill::head_empty(h) || tube_left != 0;
    let cut = rs(h).strand_cut;
    let s = super::ifs::state::ifs(h);
    let now = s.channel as i128;
    let guess = s.channel_source == "adopted";
    let failed = !s.cut_source.is_empty();
    let left = if now == 0 {
        Left::Unknown
    } else if loose {
        Left::Loose
    } else if failed {
        Left::Failed
    } else if cut {
        Left::Cut
    } else {
        Left::Unknown
    };
    if !empty && matches!(left, Left::Unknown) && !(chan != 0 && now != chan && (now == 0 || guess) || now == 0 && cut) {
        if chan != 0 && now != chan {
            h.respond_info(
                &format!("RESUME_INTERRUPTED: slot {now} is in the toolhead, not slot {chan} as when the print's place was saved: it goes on with slot {now} until the file changes the filament"),
                true,
            );
        }
        return Ok(());
    }
    let (why, text) = head_refusal(if empty { Left::Empty } else { left }, chan, now);
    if force {
        h.respond_info(&format!("RESUME_INTERRUPTED: FORCE=1, although {why}"), true);
        return Ok(());
    }
    Err(cerr(text))
}

/// The IFS module's (strand_open, tube_left, end_loose)
#[optimize(size)]
fn strand(h: &mut Host) -> (i64, i64, bool) {
    if h.pkg_i.ifs.is_none() {
        return (0, 0, false);
    }
    let s = super::ifs::state::ifs(h);
    (s.strand_open, s.tube_left, s.end_loose)
}

/// What is in the toolhead when a resume is refused: nothing, a loose old
/// end, a strand whose unload failed after its cut, one the power cut stopped
/// on its way, one nobody knows
enum Left {
    Empty,
    Loose,
    Failed,
    Cut,
    Unknown,
}

/// (why, the error's text): the toolhead empty, or the strand in it not
/// known to be through to the nozzle
#[optimize(size)]
fn head_refusal(left: Left, chan: i128, now: i128) -> (String, String) {
    let slot = |c: i128| if c == 0 { "n".to_string() } else { c.to_string() };
    let (why, what, hint) = if matches!(left, Left::Empty) {
        let name = if chan == 0 { "the print's slot".to_string() } else { format!("slot {chan}") };
        (
            "the toolhead has no filament".to_string(),
            format!("Load {name} there (IFS_LOAD SLOT={}; new filament into the slot before that if it ran out)", slot(chan)),
            String::new(),
        )
    } else if matches!(left, Left::Loose | Left::Failed | Left::Cut) {
        let loose = matches!(left, Left::Loose);
        let why = if loose {
            "only a loose end of filament is in the toolhead".to_string()
        } else if matches!(left, Left::Failed) {
            format!("the unload of slot {now} failed, so its filament may be cut and not reach the nozzle")
        } else {
            "the power went while filament was on its way in or out of the toolhead, so it isn't known whether it is through to the nozzle".to_string()
        };
        let hint = if loose { "" } else { " If you know that it is in the nozzle: RESUME_INTERRUPTED CONFIRM=1 FORCE=1 without the PAUSE" };
        (why, format!("Load it again there: IFS_LOAD SLOT={} FORCE=1", if chan != 0 { chan } else { now }), hint.to_string())
    } else {
        let (from, name) = if now == 0 { (", nor from which slot it is", "IFS_SET_CHANNEL CHANNEL=n with the slot it is from, then ") } else { ("", "") };
        let hint = if chan == 0 {
            String::new()
        } else {
            format!(" If you know that it is slot {chan}'s and in the nozzle: IFS_SET_CHANNEL CHANNEL={chan} instead, then RESUME_INTERRUPTED CONFIRM=1")
        };
        (
            format!("it isn't known whether the filament in the toolhead is through to the nozzle{from} (did the power go in a colour change?)"),
            format!("Load it again there: {name}IFS_LOAD SLOT={} FORCE=1", slot(now)),
            hint,
        )
    };
    let text = format!(
        "RESUME_INTERRUPTED: {why}, and it can't be loaded yet: that homes Z, and the print's place would be lost. Send RESUME_INTERRUPTED CONFIRM=1 FORCE=1 and, while it still heats, PAUSE: it then pauses before it prints. {what}, then RESUME.{hint}"
    );
    (why, text)
}

// Ad5xResume._saved_map: the tool map in st as far as this IFS has its
// tools and slots
#[optimize(size)]
fn saved_map(h: &mut Host, st: &PyVal) -> Option<Vec<i64>> {
    let s = h.pkg_i.ifs.as_ref()?;
    let Some(PyVal::List(saved)) = getk(st, "ifs").ok().and_then(|i| getk(i, "tool_map").ok()) else { return None };
    let slots = s.channels();
    let mut map = s.tool_map.clone();
    for (n, s) in map.iter_mut().zip(saved) {
        if let PyVal::Int(s) = s
            && i64::try_from(*s).is_ok_and(|s| slots.contains(&s))
        {
            *n = *s as i64;
        }
    }
    Some(map)
}

// Ad5xResume._tell_map: the slots this print has for its tools
#[optimize(size)]
fn tell_map(h: &mut Host, st: &PyVal) {
    let map = saved_map(h, st).unwrap_or_default();
    let moved: Vec<(usize, i64)> = map.into_iter().enumerate().filter(|&(t, s)| s != t as i64 + 1).collect();
    if moved.is_empty() {
        return;
    }
    let list: Vec<String> = moved.iter().map(|(t, s)| format!("T{t} -> slot {s}")).collect();
    h.respond_info(&format!("RESUME_INTERRUPTED: this print's tool map: {}", list.join(", ")), true);
    let s = super::ifs::state::ifs(h);
    if s.st("silk_state").is_none() {
        return;
    }
    let (full, loaded) = (s.present(), s.channel);
    for (t, s) in moved {
        if !full.contains(&s) && s != loaded {
            h.respond_info(&format!("RESUME_INTERRUPTED: slot {s} (T{t}) has no filament: put it in before the print needs it"), true);
        }
    }
}

// Ad5xResume._restore_map: a continued print's tool map, once it has started.
// Not earlier: a resume that fails must leave none behind
#[optimize(size)]
fn restore_map(h: &mut Host) -> R<()> {
    let Some(st) = rs(h).map_due.take() else { return Ok(()) };
    let now = h.monotonic();
    let Some(vsd) = h.vsd.as_ref() else { return Ok(()) };
    let path = PyVal::str(vsd.current_file.as_ref().map_or("", |f| f.name.as_str()));
    if !PyVal::Int(vsd.file_position).py_eq(getk(&st, "position")?) || basename(&path)? != basename(getk(&st, "file")?)? {
        // (another print)
        return Ok(());
    }
    let Some(map) = saved_map(h, &st) else { return Ok(()) };
    // The IFS module's own start of a print first: IFS_MAP_MODE MODE=loaded
    // maps the tools anew there
    h.ifs_catch_print_start(now).map_err(|e| PyExc::new("kiln_host.Unsupported", e))?;
    super::ifs::state::ifs(h).tool_map = map;
    Ok(())
}

// Ad5xResume.cmd_RESUME_INTERRUPTED
#[optimize(size)]
fn cmd_resume(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let r = rs(h);
    let st = match r.saved.clone().or_else(|| r.on_file.clone()) {
        Some(s) => Some(s),
        // (a file about to be removed is no interrupted print any more)
        None if rs(h).writer.removing() => None,
        None => load_state(h, false).map_err(cmd_exc)?,
    };
    let Some(st) = st else {
        return Err(cerr("RESUME_INTERRUPTED: no interrupted print"));
    };
    let now = h.monotonic();
    let state = ps_state(h, now);
    if state == "printing" || state == "paused" {
        return Err(cerr("RESUME_INTERRUPTED: a print is running"));
    }
    if let Some(refusal) = super::ad5x_setup::print_refusal(h) {
        return Err(cerr(format!("RESUME_INTERRUPTED: {refusal}")));
    }
    // Ad5xResume._wait_moves: the step count has the queued moves then
    kiln_motion::toolhead::wait_moves(h);
    watch_z(h).map_err(cmd_exc)?;
    if !rs(h).blocked.is_empty() {
        let why = rs(h).blocked.clone();
        return Err(cerr(format!("RESUME_INTERRUPTED: {}", blocked_text(&st, &why).map_err(cmd_exc)?)));
    }
    if h.pkg_i.ifs.as_ref().is_some_and(|i| i.tube_blocked) {
        return Err(cerr(
            "RESUME_INTERRUPTED: filament sits in the IFS tube above the toolhead sensor: IFS_FIND_HEAD_SLOT SLOT=n (the slot it is from) pulls it back, or IFS_SET_CHANNEL CHANNEL=0 once it is pulled out by hand; then resume",
        ));
    }
    let file = getk(&st, "file").map_err(cmd_exc)?.clone();
    let fname = as_str(&file).map_err(cmd_exc)?.to_string();
    let md = std::fs::metadata(&fname).ok().filter(|m| m.is_file());
    let position = getk(&st, "position").map_err(cmd_exc)?;
    let gone = match md {
        None => true,
        // os.path.getsize(file) < st['position']
        Some(m) => match position {
            PyVal::Int(i) => (m.len() as i128) < *i,
            PyVal::Bool(b) => (m.len() as i128) < *b as i128,
            PyVal::Float(f) => (m.len() as f64) < *f,
            PyVal::BigInt(d) => !d.starts_with('-'),
            v => return Err(internal(format!("TypeError: '<' not supported between instances of 'int' and '{}'", tname(v)))),
        },
    };
    if gone {
        return Err(cerr(format!("RESUME_INTERRUPTED: {fname} is gone or changed")));
    }
    refuse_head(h, gcmd, &st)?;
    tell_map(h, &st);
    let st = leave_out(h, st).map_err(cmd_exc)?;
    let position = getk(&st, "position").map_err(cmd_exc)?;
    let base = basename(&file).map_err(cmd_exc)?;
    let z = pct_f(idx(getk(&st, "gcode_position").map_err(cmd_exc)?, 2).map_err(cmd_exc)?, 2).map_err(cmd_exc)?;
    if gcmd.get_int("CONFIRM", Some(Some(0)), Check::NONE)?.unwrap() == 0 {
        let b = pct_d(position).map_err(cmd_exc)?;
        h.respond_info(
            &format!(
                "RESUME_INTERRUPTED: {base} at Z {z}, byte {b}. The bed must not have moved and the nozzle must still be over the print. RESUME_INTERRUPTED CONFIRM=1 to continue."
            ),
            true,
        );
        return Ok(());
    }
    rs(h).pending = Some(st.clone());
    let sd = h.vsd.as_ref().map(|v| v.sdcard_dirname.clone()).unwrap_or_default();
    let script = resume_script(h, &st, &sd).map_err(cmd_exc)?.join("\n");
    log::info(&format!("ad5x_resume: {script}"));
    h.respond_info(&format!("Resuming {base} from Z {z}"), true);
    let r = rs(h);
    r.on_file = Some(st.clone());
    r.map_due = None;
    r.resuming = true;
    r.xy_false = None;
    let lifted = r.z_lifted;
    forget_taken(h);
    if let Err(e) = h.run_script_from_command(&script) {
        if rs(h).xy_false == Some(true) {
            // X and Y are only where the state has them: with them homed the
            // next move could drive the head into the frame
            h.mh.th.kin.clear_homing_state("xy");
        }
        // Its own moves are known: it can be tried again, unless Z was
        // homed meanwhile or Klipper restarts first
        if !rs(h).z_homed {
            kiln_motion::toolhead::wait_moves(h);
            let moved = z_moved(h);
            let offsets = z_offset(h);
            let r = rs(h);
            // (as of up there: cmd_resume_z)
            let st = r.on_file.clone().unwrap();
            r.z_lifted = moved;
            r.z_limit = Z_MOVED;
            r.z_offsets = offsets;
            r.blocked.clear();
            let why = if moved.abs() > Z_MOVED { format!("Z moved {} mm in a resume that failed", py::fmt_f(moved, 2)) } else { String::new() };
            submit_state(h, with_blocked(&st, &why));
        }
        rs(h).resuming = false;
        rs(h).moves = false;
        return Err(e);
    }
    rs(h).resuming = false;
    rs(h).moves = false;
    // The file runs: Z is on the print again
    let r = rs(h);
    r.saved = None;
    r.xy_base = None;
    r.running = true;
    r.left_out = item(&st, "left_out").filter(|l| !matches!(l, PyVal::None)).cloned();
    r.map_due = Some(st.clone());
    if saved_map(h, &st).is_some() {
        // Slots picked for the next print (IFS_MAP_TOOL) are not for this
        // one: its own map counts. Now, as the IFS module takes them over at
        // the next look at its status once the print has started
        super::ifs::state::ifs(h).picks.clear();
    }
    z_here(h, Z_MOVED_PRINT);
    rs(h).z_offsets = z_offset(h);
    let st = rs(h).on_file.clone().unwrap();
    if h.mh.th.mcu.is_fileoutput() {
        if !rs(h).blocked.is_empty() || truthy(&PyVal::Float(lifted)) {
            submit_state(h, st);
        }
        rs(h).blocked.clear();
        return Ok(());
    }
    // Ad5xResume._goes_on: the file runs on where the nozzle is now, or will
    // be in a moment
    let gz = h.mh.gm.last_position[2];
    let tz = h.mh.th.commanded_pos[2];
    let e = raw_e(h);
    let r = rs(h);
    r.line_z = Some(gz);
    r.layer = Some((gz, tz));
    r.first_e = Some(e);
    offer(h, st);
    // The SD reader has the print started in a moment, but this command holds
    // the G-code lock: no line of the file and no other command runs before
    // the map is back, so whatever the user maps later stays
    for _ in 0..100 {
        let now = h.monotonic();
        if ps_state(h, now) == "printing" {
            restore_map(h).map_err(cmd_exc)?;
            // (a PAUSE can be next)
            rs(h).last_state = Some("printing".into());
            look(h);
            break;
        }
        h.pause(now + 0.01);
    }
    Ok(())
}

/// A ZMesh's params from the saved dict (ZMesh(params, name) reads them)
#[optimize(size)]
fn mesh_params(v: &PyVal) -> R<super::bed_mesh::MeshParams> {
    let PyVal::Dict(d) = v else { return exc("kiln_host.Unsupported", "the saved mesh params are not a dict") };
    let keys: Vec<String> = d.iter().map(|(k, _)| pyval::str_of(k)).collect();
    let order = if keys.iter().map(String::as_str).eq(super::bed_mesh::CALIBRATE_KEYS.iter().copied()) {
        super::bed_mesh::CALIBRATE_KEYS
    } else if keys.iter().map(String::as_str).eq(super::bed_mesh::PROFILE_KEYS.iter().copied()) {
        super::bed_mesh::PROFILE_KEYS
    } else {
        return exc("kiln_host.Unsupported", "saved mesh params in another order");
    };
    let fl = |k: &str| -> R<f64> {
        match key(d, k)? {
            PyVal::Float(f) => Ok(*f),
            PyVal::Int(i) => Ok(*i as f64),
            _ => exc("kiln_host.Unsupported", format!("a saved mesh param {k} of another type")),
        }
    };
    let it = |k: &str| -> R<i64> {
        match key(d, k)? {
            PyVal::Int(i) => Ok(*i as i64),
            _ => exc("kiln_host.Unsupported", format!("a saved mesh param {k} of another type")),
        }
    };
    let algo = match key(d, "algo")? {
        PyVal::Str(s) => s.clone(),
        _ => return exc("kiln_host.Unsupported", "a saved mesh algo of another type"),
    };
    Ok(super::bed_mesh::MeshParams {
        min_x: fl("min_x")?,
        max_x: fl("max_x")?,
        min_y: fl("min_y")?,
        max_y: fl("max_y")?,
        x_count: it("x_count")?,
        y_count: it("y_count")?,
        mesh_x_pps: it("mesh_x_pps")?,
        mesh_y_pps: it("mesh_y_pps")?,
        algo,
        tension: fl("tension")?,
        keys: order,
    })
}

// Ad5xResume.restore_mesh (_KILN_RESUME_MESH): a mesh ZMesh can't
// rebuild stops the resume script with a G-code error (Kiln d8036831)
#[optimize(size)]
fn restore_mesh(h: &mut Host) -> CResult {
    let Some(st) = rs(h).pending.clone() else { return Ok(()) };
    let none = PyVal::None;
    let mesh = get_or(&st, "mesh", &none).map_err(cmd_exc)?.clone();
    if !truthy(&mesh) {
        return Ok(());
    }
    let zm = match rebuild_mesh(&mesh) {
        Ok(zm) => zm,
        Err(e) if gcode::is_internal(&e) => {
            let text = &e.0[gcode::INTERNAL.len()..];
            if text.starts_with(pyval::UNSUPPORTED) {
                return Err(e);
            }
            // str(e): the text after the exception's type
            let m = text.split_once(": ").map_or("", |(_, m)| m);
            return Err(cerr(format!("RESUME_INTERRUPTED: can't rebuild the saved bed mesh: {m}")));
        }
        Err(e) => return Err(e),
    };
    h.bed_mesh_set_mesh(Some(zm))?;
    // The saved Z is that of the saved X and Y. When the power went the
    // nozzle was somewhere else, and with the mesh at another Z
    let Some((ax, ay)) = stopped_at(h).map_err(cmd_exc)? else { return Ok(()) };
    let p = getk(&st, "toolhead_position").map_err(cmd_exc)?;
    let n = |v: &PyVal, i: usize| num(idx(v, i)?, "+");
    let (x, y) = (n(p, 0).map_err(cmd_exc)?, n(p, 1).map_err(cmd_exc)?);
    let gz = n(getk(&st, "gcode_position").map_err(cmd_exc)?, 2).map_err(cmd_exc)?;
    let dz = h.bed_mesh_z_between((ax, ay), (x, y), gz)?;
    log::info(&format!(
        "ad5x_resume: stopped at X{} Y{}, Z {} mm off the saved one by the bed mesh",
        py::fmt_f(ax, 1),
        py::fmt_f(ay, 1),
        py::fmt_f(dz, 3)
    ));
    if dz.abs() > Z_SAME / 2. {
        let z = h.mh.th.commanded_pos[2] + dz;
        h.run_script_from_command(&format!("SET_KINEMATIC_POSITION Z={}", py::fmt_f(z, 4)))?;
    }
    Ok(())
}

// Ad5xResume.resume_z (_KILN_RESUME_Z), for a second power cut in the
// resume. MOVES=1: Z is about to move, the file says so first; MOVES=0: the
// nozzle rests, X and Y are homed: its real place goes into the file
#[optimize(size)]
fn cmd_resume_z(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let check = Check { minval: Some(Num::I(0)), maxval: Some(Num::I(1)), ..Check::NONE };
    let moves = gcmd.get_int("MOVES", None, check)?.unwrap() != 0;
    let r = rs(h);
    let Some(st) = r.pending.clone().filter(|_| r.resuming) else { return Ok(()) };
    if moves && r.xy_false.is_none() {
        r.xy_false = Some(true);
    }
    kiln_motion::toolhead::wait_moves(h);
    if !moves {
        rs(h).xy_false = Some(false);
    }
    let pos = position(h);
    let r = rs(h);
    r.moves = moves;
    if moves {
        r.blocked = RESUME_MOVED.to_string();
        let st = with_blocked(r.on_file.as_ref().unwrap(), RESUME_MOVED);
        submit_state(h, st);
    } else {
        r.blocked.clear();
        let up = with_pos(&st, pos);
        r.saved = Some(up.clone());
        r.on_file = Some(up.clone());
        submit_state(h, up);
        z_here(h, Z_MOVED_PRINT);
        xy_here(h);
    }
    if !moves || h.mh.th.mcu.is_fileoutput() {
        return Ok(());
    }
    let end = h.monotonic() + WRITE_WAIT;
    while !rs(h).writer.idle() && h.monotonic() < end {
        let t = h.monotonic() + 0.02;
        h.pause(t);
    }
    Ok(())
}

// restore_mesh's bed_mesh.ZMesh(params, name) and build_mesh(points); a
// Python exception as an internal error
#[optimize(size)]
fn rebuild_mesh(mesh: &PyVal) -> Result<super::bed_mesh::ZMesh, CommandError> {
    let params = getk(mesh, "params").map_err(cmd_exc)?;
    // ZMesh.__init__ reads these first, in this order: a missing one is
    // its KeyError
    for k in ["min_x", "max_x", "min_y", "max_y", "algo", "mesh_x_pps", "mesh_y_pps", "x_count", "y_count"] {
        getk(params, k).map_err(cmd_exc)?;
    }
    let params = mesh_params(params).map_err(cmd_exc)?;
    let name = match getk(mesh, "name").map_err(cmd_exc)? {
        PyVal::Str(s) => s.clone(),
        _ => return Err(internal("kiln_host.Unsupported: a saved mesh name that isn't a str")),
    };
    let mut rows = Vec::new();
    for r in seq(getk(mesh, "points").map_err(cmd_exc)?).map_err(cmd_exc)? {
        let mut row = Vec::new();
        for z in seq(r).map_err(cmd_exc)? {
            row.push(num(z, "+").map_err(cmd_exc)?);
        }
        rows.push(row);
    }
    let mut zm = super::bed_mesh::ZMesh::new(&params, &name)?;
    zm.build_mesh(super::bed_mesh::ZMatrix { rows, tuples: false })?;
    Ok(zm)
}

/// The head is at the Y endstop, wherever the state has it: the way off it
/// must not leave the axis (at the cutter Y is -8)
#[optimize(size)]
fn way_off(endstop: f64, positive_dir: bool) -> String {
    format!("SET_KINEMATIC_POSITION Y={}\nG91\nG1 Y{} F600\nG90", f4(endstop), if positive_dir { -20 } else { 20 })
}

// load_config's backoff (_KILN_RESUME_Y_BACKOFF): Klipper names the Y
// endstop after its rail, "stepper_y" (issue #114); "y" is still accepted
#[optimize(size)]
fn cmd_backoff(h: &mut Host) -> CResult {
    let pressed = h
        .pkg_m1
        .query_endstops
        .as_ref()
        .map(|q| q.last_state.iter().filter(|(n, _)| n == "stepper_y" || n == "y").any(|(_, v)| *v != 0))
        .unwrap_or(false);
    if pressed {
        let rail = &h.rails[1];
        let script = way_off(rail.position_endstop, rail.homing_positive_dir);
        h.run_script_from_command(&script)?;
    }
    Ok(())
}

// load_config's select (_KILN_RESUME_SELECT)
#[optimize(size)]
fn cmd_select(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    h.sd_reset_file();
    let file = gcmd.get("FILE", None)?.unwrap();
    h.sd_load_file(&file, true)
}

#[cfg(test)]
mod tests {
    use super::*;

    // _leave_out: what of a pause's Z offset steps stays in the resume, as
    // test_ad5x_resume.py has it
    #[test]
    #[optimize(size)]
    fn step_left_out() {
        let f = |v: f64| PyVal::Float(v);
        let st = |z: f64| {
            PyVal::dict(vec![
                ("homing_origin", PyVal::List(vec![f(0.), f(0.), f(z), f(0.)])),
                ("before_pause", PyVal::List(vec![f(-0.05), f(0.02)])),
            ])
        };
        for steps in [&[-0.3][..], &[-0.05; 4], &[-0.11], &[-0.3, 0.15], &[0.1, -0.25]] {
            let s = without_step(st(steps.iter().fold(-0.05, |z, d| z + d))).unwrap();
            assert_eq!(origin_z(&s).unwrap(), -0.05, "{steps:?}");
            assert!(item(&s, "before_pause").is_none());
            assert!(idx(item(&s, "left_out").unwrap(), 1).unwrap().py_eq(&f(0.02)));
            // a second power cut in that resume: once
            assert!(without_step(s.clone()).unwrap().py_eq(&s));
        }
        for steps in [&[-0.1][..], &[-0.05; 2], &[-0.02; 5], &[-0.3, 0.25], &[0.3], &[0.1, 0.2], &[-0.2, 0.5]] {
            let z = steps.iter().fold(-0.05, |z, d| z + d);
            let s = without_step(st(z)).unwrap();
            assert_eq!(origin_z(&s).unwrap(), z, "{steps:?}");
            assert!(item(&s, "before_pause").is_none() && item(&s, "left_out").is_none());
        }
    }

    #[test]
    #[optimize(size)]
    fn paths_as_posixpath() {
        // CPython's posixpath.relpath / normpath
        for (p, s, want) in [
            ("/a/b/c.gcode", "/a/x", "../b/c.gcode"),
            ("/home/k/g/s/x.g", "/home/k/g", "s/x.g"),
            ("/home/k/g/x.g", "/home/k/g/", "x.g"),
            ("/x.g", "/", "x.g"),
            ("/a/./b/../c", "/a", "c"),
            ("/a", "/a", "."),
            ("//a/b", "/a", "b"),
            ("/a/b", "//a", "b"),
        ] {
            assert_eq!(relpath(p, s), want, "relpath({p:?}, {s:?})");
        }
        for (p, want) in [("", "."), ("/", "/"), ("//", "//"), ("///a//b/", "/a/b"), ("a/../../b", "../b"), ("/../a", "/a"), ("./", "."), ("a/./b/.", "a/b")] {
            assert_eq!(kiln_config::pyos::normpath(p), want, "normpath({p:?})");
        }
        assert_eq!(basename(&PyVal::str("/a/b/c.gcode")).unwrap(), "c.gcode");
        assert_eq!(basename(&PyVal::Int(5)).unwrap_err().text(), "TypeError: expected str, bytes or os.PathLike object, not int");
    }

    #[test]
    #[optimize(size)]
    fn check_state_as_cpython() {
        // tools/edge-oracle/kiln/r_resume_cases.py: CPython's check_state
        let cases = pyval::json_loads(include_str!("ad5x_resume_cases.json")).unwrap();
        let PyVal::List(cases) = cases else { panic!("cases") };
        assert_eq!(cases.len(), 136);
        for c in &cases {
            let PyVal::Dict(d) = c else { panic!("case") };
            let text = match dict_get_str(d, "state") {
                Some(PyVal::Str(t)) => t.clone(),
                _ => panic!("state"),
            };
            let st = pyval::json_loads(&text).unwrap();
            let got = match check_state(&st) {
                Ok(Some(w)) => (PyVal::Str(w), PyVal::None),
                Ok(None) => (PyVal::None, PyVal::None),
                Err(e) => (PyVal::None, PyVal::Str(e.text())),
            };
            let want = (dict_get_str(d, "why").unwrap().clone(), dict_get_str(d, "exc").unwrap().clone());
            assert!(got.0.py_eq(&want.0) && got.1.py_eq(&want.1), "{text}: {got:?} != {want:?}");
        }
    }

    #[test]
    #[optimize(size)]
    fn extra_axes_as_test_ad5x_resume() {
        // tools/test_ad5x_resume.py (Kiln 05b05fd4): Klipper v0.14's extra
        // axes (manual_stepper GCODE_AXIS) and states without axis_map
        let good = pyval::json_loads(include_str!("../../../../data/kiln-fs/r-resume/pd/print_resume.json")).unwrap();
        let with = |kv: &[(&str, &str)]| {
            let PyVal::Dict(mut d) = good.clone() else { panic!("state") };
            for (k, v) in kv {
                let v = pyval::json_loads(v).unwrap();
                match d.iter_mut().find(|(n, _)| n.py_eq(&PyVal::str(k))) {
                    Some(e) => e.1 = v,
                    None => d.push((PyVal::str(k), v)),
                }
            }
            PyVal::Dict(d)
        };
        let am5 = r#"{"X": 0, "Y": 1, "Z": 2, "A": 3, "E": 4}"#;
        // passes, E by axis_map / index 3
        for (st, e) in [
            (with(&[("gcode_position", "[100.0, 100.0, 3.2, 77.0, 412.5]"), ("axis_map", am5)]), 4),
            (good.clone(), 3),
            (with(&[("axis_map", "null")]), 3),
            (with(&[("layer", "[40, 0]"), ("top_z", "7.2")]), 3),
            (with(&[("layer", "null"), ("top_z", "null")]), 3),
            (with(&[("axis_map", r#"{"X": 0, "Y": 1, "Z": 2, "E": 3}"#)]), 3),
        ] {
            assert_eq!(check_state(&st).unwrap(), None, "{st:?}");
            assert!(e_index(&st).unwrap().py_eq(&PyVal::Int(e)));
        }
        // refused
        for (kv, why) in [
            (vec![("gcode_position", "[1.0, 2.0, 3.0]")], "no gcode_position"),
            (vec![("axis_map", r#"{"X": 0, "Y": 1, "Z": 2, "E": 4}"#)], "no gcode_position E"),
            (vec![("axis_map", r#""XYZE""#)], "bad axis_map"),
            (vec![("gcode_position", r#"[1.0, 2.0, 3.0, 4.0, "e"]"#), ("axis_map", am5)], "no gcode_position E"),
            (vec![("layer", "[3]")], "bad layer"),
            (vec![("layer", "[3, -1]")], "bad layer"),
            (vec![("layer", "[3, true]")], "bad layer"),
            (vec![("layer", "[3, 2.0]")], "bad layer"),
            (vec![("layer", "false")], "bad layer"),
            (vec![("top_z", r#""7""#)], "bad top_z"),
            (vec![("top_z", "true")], "bad top_z"),
        ] {
            assert_eq!(check_state(&with(&kv)).unwrap().as_deref(), Some(why), "{kv:?}");
        }
    }

    #[test]
    #[optimize(size)]
    fn python_errors_of_the_state() {
        let st = pyval::json_loads(r#"{"a": [1, 2], "f": 1.5, "s": "x", "n": null}"#).unwrap();
        assert_eq!(getk(&st, "b").unwrap_err().text(), "KeyError: 'b'");
        assert_eq!(getk(getk(&st, "a").unwrap(), "x").unwrap_err().text(), "TypeError: list indices must be integers or slices, not str");
        assert_eq!(idx(getk(&st, "a").unwrap(), 2).unwrap_err().text(), "IndexError: list index out of range");
        assert_eq!(unpack(getk(&st, "a").unwrap(), 3).unwrap_err().text(), "ValueError: not enough values to unpack (expected 3, got 2)");
        assert_eq!(unpack(getk(&st, "f").unwrap(), 3).unwrap_err().text(), "TypeError: cannot unpack non-iterable float object");
        assert_eq!(get_or(getk(&st, "a").unwrap(), "x", &PyVal::None).unwrap_err().text(), "AttributeError: 'list' object has no attribute 'get'");
        assert_eq!(pct_f(getk(&st, "s").unwrap(), 2).unwrap_err().text(), "TypeError: must be real number, not str");
        assert_eq!(pct_d(getk(&st, "n").unwrap()).unwrap_err().text(), "TypeError: %d format: a real number is required, not NoneType");
        assert_eq!(pct_d(&PyVal::Float(2.9)).unwrap(), "2");
        assert_eq!(pct_d(&PyVal::Bool(true)).unwrap(), "1");
        assert_eq!(pct_f(&PyVal::Bool(true), 4).unwrap(), "1.0000");
        assert_eq!(num(getk(&st, "s").unwrap(), "*").unwrap_err().text(), "TypeError: can't multiply sequence by non-int of type 'float'");
        assert_eq!(num(getk(&st, "n").unwrap(), "-").unwrap_err().text(), "TypeError: unsupported operand type(s) for -: 'NoneType' and 'float'");
        // st.get('format') == FORMAT: 1, 1.0 and True are equal in Python
        for f in [PyVal::Int(1), PyVal::Float(1.), PyVal::Bool(true)] {
            assert!(f.py_eq(&PyVal::Int(FORMAT)));
        }
        assert!(!PyVal::str("1").py_eq(&PyVal::Int(FORMAT)));
        assert!(!truthy(&PyVal::str("")) && truthy(&PyVal::Float(f64::NAN)) && !truthy(&PyVal::List(vec![])));
    }

    // ---- the writer thread (Kiln resume-nonblock) ----

    #[optimize(size)]
    fn tmpdir(name: &str) -> String {
        let d = std::env::temp_dir().join(format!("kiln-resume-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        d.to_str().unwrap().to_string()
    }

    #[optimize(size)]
    fn state(n: i128) -> PyVal {
        PyVal::dict(vec![("format", PyVal::Int(FORMAT)), ("position", PyVal::Int(n)), ("time", PyVal::Float(0.25))])
    }

    #[optimize(size)]
    fn ops(w: &Writer) -> Vec<&'static str> {
        w.shared.0.lock().unwrap().ops.clone()
    }

    #[optimize(size)]
    fn ms(n: u64) {
        std::thread::sleep(std::time::Duration::from_millis(n));
    }

    #[optimize(size)]
    fn on_disk(path: &str) -> Option<String> {
        std::fs::read_to_string(path).ok()
    }

    #[optimize(size)]
    fn text(n: i128) -> Option<String> {
        Some(pyval::json_dumps(&state(n)).unwrap())
    }

    struct Ctx {
        reactor: kiln_reactor::Reactor<Ctx>,
        writer: Writer,
        path: String,
        /// how long submit() held the tick, when the next timer ran
        submit_took: f64,
        next_at: f64,
        /// the writer's log lines, as the reactor got them
        logged: Vec<(u8, String)>,
    }

    impl kiln_reactor::Root for Ctx {
        #[optimize(size)]
        fn reactor(&self) -> &kiln_reactor::Reactor<Ctx> {
            &self.reactor
        }
    }

    // A write that takes 0.8 s (the eMMC fsync of the user's log) doesn't
    // hold the reactor: the tick returns at once and a timer due 50 ms
    // later runs on time; the slow write's warning comes through the
    // reactor's async callback; the file is the state's json.dumps
    #[test]
    #[optimize(size)]
    fn slow_write_does_not_block_the_reactor() {
        let dir = tmpdir("slow");
        let path = format!("{dir}/print_resume.json");
        let reactor = kiln_reactor::Reactor::new(kiln_reactor::Clock::Live);
        let ah = reactor.async_handle();
        let rep: Report = std::sync::Arc::new(move |level, text| {
            ah.register_async_callback(
                "ad5x_resume",
                move |c: &mut Ctx, _| {
                    c.logged.push((level, text));
                    c.reactor.end();
                },
                NOW,
            )
        });
        let mut c = Ctx {
            reactor,
            writer: Writer { delay: 0.8, report: Some(rep), ..Writer::default() },
            path: path.clone(),
            submit_took: f64::NAN,
            next_at: f64::NAN,
            logged: Vec::new(),
        };
        let t0 = c.reactor.monotonic();
        c.reactor.register_timer(
            "_tick",
            Rc::new(|c: &mut Ctx, _| {
                let t = std::time::Instant::now();
                let p = c.path.clone();
                c.writer.submit(p, state(7));
                c.submit_took = t.elapsed().as_secs_f64();
                NEVER
            }),
            NOW,
        );
        c.reactor.register_timer(
            "next",
            Rc::new(|c: &mut Ctx, _| {
                c.next_at = c.reactor.monotonic();
                NEVER
            }),
            t0 + 0.05,
        );
        // (no warning through the reactor: the test ends, failing)
        c.reactor.register_timer(
            "give_up",
            Rc::new(|c: &mut Ctx, _| {
                c.reactor.end();
                NEVER
            }),
            t0 + 3.,
        );
        kiln_reactor::Reactor::run(&mut c);
        let late = c.next_at - t0;
        assert!(c.submit_took < 0.05, "the tick waited {} s for the write", c.submit_took);
        assert!(late < 0.4, "the next timer ran {late} s after the start");
        assert_eq!(c.logged.len(), 1);
        assert_eq!(c.logged[0].0, log::WARNING);
        let want = format!("ad5x_resume: saving {path} took ");
        assert!(c.logged[0].1.starts_with(&want) && c.logged[0].1.ends_with(" s (slow storage; Klipper went on meanwhile)"), "{:?}", c.logged);
        assert!(c.writer.flush(5.));
        assert_eq!(std::fs::read_to_string(&path).unwrap(), pyval::json_dumps(&state(7)).unwrap());
        assert!(!std::path::Path::new(&format!("{path}.tmp")).exists());
        let _ = std::fs::remove_dir_all(&dir);
    }

    // At most one write in flight; states queued meanwhile: only the newest
    #[test]
    #[optimize(size)]
    fn newest_state_wins() {
        let dir = tmpdir("newest");
        let path = format!("{dir}/s.json");
        let mut w = Writer { delay: 0.3, ..Writer::default() };
        w.submit(path.clone(), state(1));
        std::thread::sleep(std::time::Duration::from_millis(50));
        for n in 2..=5 {
            w.submit(path.clone(), state(n));
        }
        assert!(w.flush(5.));
        assert_eq!(std::fs::read_to_string(&path).unwrap(), pyval::json_dumps(&state(5)).unwrap());
        assert_eq!(ops(&w), ["rename", "sync", "rename", "sync"], "1 in flight, then 5");
        let _ = std::fs::remove_dir_all(&dir);
    }

    // A remove (print end, CLEAR_INTERRUPTED) while an older state is being
    // written or waits: the file stays removed; a later state is written
    #[test]
    #[optimize(size)]
    fn a_refusal_overtakes_the_offer_under_way() {
        let dir = tmpdir("refusal");
        let path = format!("{dir}/s.json");
        let mut w = Writer { delay: 0.3, ..Writer::default() };
        let up = with_blocked(&state(1), LIFT_MOVED);
        w.submit(path.clone(), state(1));
        std::thread::sleep(std::time::Duration::from_millis(50));
        w.submit(path.clone(), up.clone());
        assert!(w.flush(5.));
        assert_eq!(std::fs::read_to_string(&path).unwrap(), pyval::json_dumps(&up).unwrap());
        assert_eq!(ops(&w), ["rename", "sync"], "the refusal only");
        // a refusal under way is written, whatever waits
        w.submit(path.clone(), up.clone());
        std::thread::sleep(std::time::Duration::from_millis(50));
        w.submit(path.clone(), up);
        assert!(w.flush(5.));
        assert_eq!(ops(&w).len(), 6);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    #[optimize(size)]
    fn remove_beats_a_late_write() {
        let dir = tmpdir("remove");
        let path = format!("{dir}/s.json");
        std::fs::write(&path, "old").unwrap();
        let mut w = Writer { delay: 0.3, ..Writer::default() };
        w.submit(path.clone(), state(1));
        std::thread::sleep(std::time::Duration::from_millis(50));
        w.submit(path.clone(), state(2));
        w.remove(path.clone());
        assert!(w.removing());
        assert!(w.flush(5.));
        assert!(!w.removing());
        assert!(!std::path::Path::new(&path).exists(), "an older state came back after the remove");
        assert!(!std::path::Path::new(&format!("{path}.tmp")).exists());
        assert_eq!(ops(&w), ["unlink", "sync"]);
        w.submit(path.clone(), state(3));
        assert!(w.flush(5.));
        assert_eq!(std::fs::read_to_string(&path).unwrap(), pyval::json_dumps(&state(3)).unwrap());
        let _ = std::fs::remove_dir_all(&dir);
    }

    // StateWriter: a write that fails (OSError) is logged ("can't save",
    // INFO) and the writer goes on: the next state is written. The
    // "saving ... took" line of a slow write is left out: a loaded test
    // machine can take over SLOW_WRITE for the second write
    #[test]
    #[optimize(size)]
    fn failed_write_logged_next_written() {
        let dir = tmpdir("failed");
        let path = format!("{dir}/sub/s.json");
        let logged = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
        let l2 = logged.clone();
        let slow = format!("ad5x_resume: saving {path} took ");
        let rep: Report = std::sync::Arc::new(move |level, text: String| {
            if !(level == log::WARNING && text.starts_with(&slow)) {
                l2.lock().unwrap().push((level, text));
            }
        });
        let mut w = Writer { report: Some(rep), ..Writer::default() };
        w.submit(path.clone(), state(1));
        assert!(w.flush(5.));
        {
            let l = logged.lock().unwrap();
            assert_eq!(l.len(), 1, "{l:?}");
            assert_eq!(l[0].0, log::INFO);
            assert_eq!(l[0].1, format!("ad5x_resume: can't save {path}: [Errno 2] No such file or directory: '{path}.tmp'"));
        }
        assert!(!std::path::Path::new(&path).exists());
        std::fs::create_dir_all(format!("{dir}/sub")).unwrap();
        w.submit(path.clone(), state(2));
        assert!(w.flush(5.));
        assert_eq!(std::fs::read_to_string(&path).unwrap(), pyval::json_dumps(&state(2)).unwrap());
        assert_eq!(logged.lock().unwrap().len(), 1);
        let _ = std::fs::remove_dir_all(&dir);
    }

    // klippy:disconnect: the write waiting is done before stop() returns,
    // later states are refused; a write past the timeout: false
    #[test]
    #[optimize(size)]
    fn stop_writes_what_is_due() {
        let dir = tmpdir("stop");
        let path = format!("{dir}/s.json");
        let mut w = Writer { delay: 0.2, ..Writer::default() };
        w.submit(path.clone(), state(1));
        w.submit(path.clone(), state(2));
        assert!(w.stop(&path, FLUSH_TIMEOUT));
        assert_eq!(std::fs::read_to_string(&path).unwrap(), pyval::json_dumps(&state(2)).unwrap());
        w.submit(path.clone(), state(3));
        assert!(w.flush(1.));
        assert_eq!(std::fs::read_to_string(&path).unwrap(), pyval::json_dumps(&state(2)).unwrap());
        let mut w = Writer { delay: 0.5, ..Writer::default() };
        w.submit(path.clone(), state(4));
        assert!(!w.flush(0.1));
        assert!(w.flush(5.));
        let _ = std::fs::remove_dir_all(&dir);
    }

    // A print's end while storage is slow: remove() and the next print's
    // submit() return at once; the thread removes, syncs the folder, then
    // writes the new state, which stays
    #[test]
    #[optimize(size)]
    fn remove_then_the_next_prints_state() {
        let dir = tmpdir("next");
        let path = format!("{dir}/s.json");
        std::fs::write(&path, "old").unwrap();
        let mut w = Writer::default();
        w.shared.0.lock().unwrap().file_delay = 0.3;
        let t = std::time::Instant::now();
        w.remove(path.clone());
        ms(50);
        w.submit(path.clone(), state(1));
        assert!(w.removing());
        assert!(t.elapsed().as_secs_f64() < 0.25, "the caller waited for the file");
        assert_eq!(on_disk(&path).as_deref(), Some("old"));
        assert!(w.flush(10.));
        assert_eq!(ops(&w), ["unlink", "sync", "rename", "sync"]);
        assert_eq!(on_disk(&path), text(1));
        let _ = std::fs::remove_dir_all(&dir);
    }

    // Saves and removals in any order: the file as the last one asked
    #[test]
    #[optimize(size)]
    fn any_order_ends_as_asked() {
        let dir = tmpdir("order");
        let path = format!("{dir}/s.json");
        let mut w = Writer::default();
        let mut x = 20261222u32;
        for i in 0..600 {
            x = x.wrapping_mul(1664525).wrapping_add(1013904223);
            let r = x >> 24;
            if i % 7 == 0 {
                w.shared.0.lock().unwrap().file_delay = (r % 4) as f64 * 0.0005;
            }
            let want = if r < 100 {
                w.remove(path.clone());
                None
            } else {
                w.submit(path.clone(), state(i));
                text(i)
            };
            if r % 5 == 0 {
                ms((r % 3) as u64);
            }
            if i % 20 == 19 {
                assert!(w.flush(10.));
                assert_eq!(on_disk(&path), want, "after request {i}");
            }
        }
        // each folder sync comes straight after its removal or rename, and
        // each rename has one
        let o = ops(&w);
        assert!((0..o.len()).all(|i| o[i] != "sync" || o[i - 1] != "sync"));
        assert!((0..o.len()).all(|i| o[i] != "rename" || o[i + 1] == "sync"));
        let _ = std::fs::remove_dir_all(&dir);
    }

    // A state the nozzle hasn't reached: written and synced beforehand, at
    // the release only renamed, then the folder synced; a later one released:
    // the ones before it dropped; one that isn't held doesn't wait; klippy's
    // exit writes none of them and leaves no .tmp
    #[test]
    #[optimize(size)]
    fn held_until_released() {
        let dir = tmpdir("held");
        let path = format!("{dir}/s.json");
        let tmp = format!("{path}.tmp");
        let mut w = Writer::default();
        let wait = |w: &Writer, n: usize| {
            for _ in 0..500 {
                if ops(w).iter().filter(|o| **o == "prepare").count() == n && w.flush(5.) {
                    return;
                }
                ms(10);
            }
            panic!("not prepared: {:?}", ops(w));
        };
        // (the thread drops it after flush() and stop() have returned)
        let tmp_gone = || {
            for _ in 0..500 {
                if on_disk(&tmp).is_none() {
                    break;
                }
                ms(10);
            }
        };
        let n1 = w.submit_held(path.clone(), state(1));
        w.submit_held(path.clone(), state(2));
        wait(&w, 1);
        assert_eq!((on_disk(&path), on_disk(&tmp)), (None, text(1)));
        w.release(n1);
        wait(&w, 2);
        assert_eq!((on_disk(&path), on_disk(&tmp)), (text(1), text(2)));
        assert_eq!(ops(&w), ["prepare", "rename", "sync", "prepare"]);
        let n3 = w.submit_held(path.clone(), state(3));
        w.release(n3);
        assert!(w.flush(5.));
        assert_eq!(on_disk(&path), text(3));
        assert!(w.shared.0.lock().unwrap().held.is_empty());
        w.submit_held(path.clone(), state(4));
        w.submit(path.clone(), state(5));
        assert!(w.flush(5.));
        assert_eq!(on_disk(&path), text(5));
        // one of them dropped: the others stay, oldest first
        let n = w.submit_held(path.clone(), state(8));
        let m = w.submit_held(path.clone(), state(9));
        w.submit_held(path.clone(), state(10));
        w.drop_one(m);
        w.drop_one(m);
        let held = |w: &Writer| w.shared.0.lock().unwrap().held.iter().map(|h| h.0).collect::<Vec<_>>();
        assert_eq!(held(&w), [n - 1, n, n + 2]);
        w.release(n);
        assert!(w.flush(5.));
        assert_eq!((on_disk(&path), held(&w)), (text(8), vec![n + 2]));
        w.submit(path.clone(), state(5));
        assert!(w.flush(5.));
        assert!(w.stop(&path, FLUSH_TIMEOUT));
        tmp_gone();
        assert_eq!((on_disk(&path), on_disk(&tmp)), (text(5), None));
        // dropped (the print failed), and one that can't be written: tried
        // once, said when it is released
        let logged = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
        let l2 = logged.clone();
        let rep: Report = std::sync::Arc::new(move |_, text: String| l2.lock().unwrap().push(text));
        let bad = format!("{dir}/sub/s.json");
        let mut w = Writer { report: Some(rep), ..Writer::default() };
        let n = w.submit_held(bad.clone(), state(6));
        wait(&w, 1);
        ms(50);
        assert_eq!((ops(&w).len(), logged.lock().unwrap().len()), (1, 0));
        w.release(n);
        assert!(w.flush(5.));
        assert_eq!(logged.lock().unwrap().len(), 1);
        assert!(logged.lock().unwrap()[0].contains("can't save"));
        let n = w.submit_held(path.clone(), state(7));
        wait(&w, 2);
        w.drop_held();
        w.release(n);
        assert!(w.flush(5.));
        tmp_gone();
        assert_eq!((on_disk(&path), on_disk(&tmp)), (text(5), None));
        let _ = std::fs::remove_dir_all(&dir);
    }

    // _refuse_empty_head without a saved slot (with one: l153, l154)
    #[test]
    #[optimize(size)]
    fn empty_head_no_slot() {
        let (why, t) = head_refusal(Left::Empty, 0, 0);
        assert_eq!(why, "the toolhead has no filament");
        assert!(t.ends_with("Load the print's slot there (IFS_LOAD SLOT=n; new filament into the slot before that if it ran out), then RESUME."), "{t}");
        assert!(head_refusal(Left::Empty, 3, 2).1.contains("Load slot 3 there (IFS_LOAD SLOT=3; new"));
    }

    #[test]
    #[optimize(size)]
    fn head_not_known() {
        let (why, t) = head_refusal(Left::Unknown, 3, 0);
        assert!(why.ends_with("through to the nozzle, nor from which slot it is (did the power go in a colour change?)"), "{why}");
        assert!(t.contains("IFS_SET_CHANNEL CHANNEL=n with the slot it is from, then IFS_LOAD SLOT=n FORCE=1, then RESUME. If you know that it is slot 3's"), "{t}");
        let (why, t) = head_refusal(Left::Unknown, 3, 2);
        assert!(why.ends_with("through to the nozzle (did the power go in a colour change?)"), "{why}");
        assert!(t.contains("Load it again there: IFS_LOAD SLOT=2 FORCE=1, then RESUME. If"), "{t}");
        assert!(t.ends_with("IFS_SET_CHANNEL CHANNEL=3 instead, then RESUME_INTERRUPTED CONFIRM=1"), "{t}");
        // a strand cut on its way, a loose old end: the print's slot, else
        // the recorded one
        let (why, t) = head_refusal(Left::Cut, 3, 2);
        assert!(why.starts_with("the power went while filament was on its way"), "{why}");
        assert!(t.ends_with("IFS_LOAD SLOT=3 FORCE=1, then RESUME. If you know that it is in the nozzle: RESUME_INTERRUPTED CONFIRM=1 FORCE=1 without the PAUSE"), "{t}");
        let (why, t) = head_refusal(Left::Loose, 0, 2);
        assert_eq!(why, "only a loose end of filament is in the toolhead");
        assert!(t.ends_with("IFS_LOAD SLOT=2 FORCE=1, then RESUME."), "{t}");
        let (why, t) = head_refusal(Left::Failed, 3, 2);
        assert_eq!(why, "the unload of slot 2 failed, so its filament may be cut and not reach the nozzle");
        assert!(t.ends_with("IFS_LOAD SLOT=3 FORCE=1, then RESUME. If you know that it is in the nozzle: RESUME_INTERRUPTED CONFIRM=1 FORCE=1 without the PAUSE"), "{t}");
        // cut, but no slot known in either
        let (_, t) = head_refusal(Left::Unknown, 0, 0);
        assert!(t.ends_with("IFS_LOAD SLOT=n FORCE=1, then RESUME."), "{t}");
    }

    // the way off the Y endstop: from its own place, away from it
    #[test]
    #[optimize(size)]
    fn way_off_y() {
        assert_eq!(way_off(220., true), "SET_KINEMATIC_POSITION Y=220.0000\nG91\nG1 Y-20 F600\nG90");
        assert_eq!(way_off(-2., false), "SET_KINEMATIC_POSITION Y=-2.0000\nG91\nG1 Y20 F600\nG90");
    }

    // print_move as CPython's (ad5x_resume.print_move, move['E'])
    #[test]
    #[optimize(size)]
    fn print_moves() {
        for (line, e) in [
            ("G1 X1 Y2 E.3", Some(0.3)),
            ("  G1  Y2 E-1e-1 ; X", Some(-0.1)),
            ("G2 X1 Y2 I1 J0 E1_0", Some(10.)),
            ("G0 X1 E2 E3;", Some(3.)),
            ("G1 E5 F300", None),
            ("G1 X1 Y2", None),
            ("G1 X1 Yellow E1", None),
            ("G1X1E1", Some(1.)),
            ("G1X10Y5E1", Some(1.)),
            ("G1 X1Y2E3 ; E4", Some(3.)),
            ("G1 X1 Y2E3", Some(3.)),
            ("G3X-1.5Y.5I1J0E-.2", Some(-0.2)),
            ("G1X1Y2", None),
            ("G1X1YellowE1", None),
            ("G1X1E", None),
            ("G1E1", None),
            ("G1X1.2.3E1", None),
            ("G10X1E1", None),
            ("g1x1e1", None),
            ("\x1cG3X-1.5Y.5I1J0E-.2\x1f", Some(-0.2)),
            ("G1X1 E2. E+3", Some(3.)),
            ("G1X1E1e1", None),
            ("G1X1E.", None),
            ("G1X E1", None),
            ("G1 X1_0E1", None),
            ("G10 X1 E1", None),
            ("g1 X1 E1", None),
            ("; G1 X1 E1", None),
            ("", None),
        ] {
            assert_eq!(print_move(line), e, "{line:?}");
        }
    }

    // klippy's exit with a removal due: done before stop() returns, behind
    // a write that ends in time or not; the old thread touches nothing of
    // the next start's
    #[test]
    #[optimize(size)]
    fn stop_with_a_removal_due() {
        let dir = tmpdir("stoprm");
        let path = format!("{dir}/s.json");
        std::fs::write(&path, "old").unwrap();
        let mut w = Writer { delay: 0.2, ..Writer::default() };
        w.submit(path.clone(), state(1));
        ms(50);
        w.remove(path.clone());
        assert!(w.stop(&path, FLUSH_TIMEOUT));
        assert_eq!(on_disk(&path), None);
        std::fs::write(&path, "old").unwrap();
        let mut w = Writer { delay: 0.8, ..Writer::default() };
        w.submit(path.clone(), state(2));
        ms(50);
        w.remove(path.clone());
        assert!(!w.stop(&path, 0.1));
        assert_eq!(on_disk(&path), None);
        assert!(!w.removing());
        let mut next = Writer::default();
        next.submit(path.clone(), state(3));
        assert!(next.flush(5.));
        ms(1200);
        assert!(ops(&w).is_empty(), "{:?}", ops(&w));
        assert_eq!(on_disk(&path), text(3));
        let _ = std::fs::remove_dir_all(&dir);
    }
}
