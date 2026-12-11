//! km.* text commands (the MAKCU-style API decoded by the FPGA, rtl/km_cmd.v).
//! Every command is one line ending in CR LF.

/// Button numbers as km.* uses them: bit n of the button byte.
pub const BUTTONS: [&str; 5] = ["left", "right", "middle", "side1", "side2"];

/// Every km.* name this program sends.  A test checks each is in the FPGA's name table
/// (sim/gen_km_names.py), so the two cannot drift apart.
pub const USED: [&str; 16] = [
    "move", "wheel", "left", "right", "middle", "side1", "side2", "click", "buttons", "version",
    "lock_mx", "lock_my", "curve", "play", "stop", "echo",
];

/// Largest movement on one axis that one km.move carries; the FPGA cuts anything
/// beyond it down to this.
pub const MOVE_MAX: i32 = 32767;

/// Most steps the FPGA's step memory holds, and the limits of one step.
pub const CURVE_STEPS: usize = 2048;
pub const CURVE_MAX_DT_US: u32 = 4095;
pub const CURVE_MAX_D: i32 = 2047;

/// One step of a stored curve: move (dx, dy) evenly over dt_us microseconds.
pub fn curve(index: usize, dt_us: u32, dx: i32, dy: i32) -> String {
    format!("km.curve({index},{dt_us},{dx},{dy})\r\n")
}
/// Play `count` stored steps starting at `first`.
pub fn play(first: usize, count: usize) -> String {
    format!("km.play({first},{count})\r\n")
}
/// Answers 1 while a curve or a spread move is still playing.
pub fn playing() -> &'static str {
    "km.play()\r\n"
}
pub fn stop() -> &'static str {
    "km.stop()\r\n"
}
/// A straight move spread over `ms` milliseconds.
pub fn mv_spread(dx: i32, dy: i32, ms: u32) -> String {
    format!("km.move({dx},{dy},{ms})\r\n")
}

pub fn mv(dx: i32, dy: i32) -> String {
    format!("km.move({dx},{dy})\r\n")
}
pub fn wheel(n: i32) -> String {
    format!("km.wheel({n})\r\n")
}
pub fn button(n: usize, down: bool) -> String {
    format!("km.{}({})\r\n", BUTTONS[n], down as u8)
}
pub fn click(n: usize) -> String {
    format!("km.click({n})\r\n")
}
pub fn button_stream(on: bool) -> String {
    format!("km.buttons({})\r\n", on as u8)
}
pub fn version() -> &'static str {
    "km.version()\r\n"
}
/// With echo off the FPGA sends nothing at all, not even the prompt, for a command that
/// returns no value.
pub fn echo(on: bool) -> String {
    format!("km.echo({})\r\n", on as u8)
}
pub fn lock_axes(x: bool, y: bool) -> String {
    format!("km.lock_mx({})\r\nkm.lock_my({})\r\n", x as u8, y as u8)
}

pub fn button_index(name: &str) -> Option<usize> {
    BUTTONS.iter().position(|b| *b == name).or_else(|| name.parse().ok().filter(|&n: &usize| n < 5))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names_match_the_fpga_table() {
        let p = concat!(env!("CARGO_MANIFEST_DIR"), "/../../sim/gen_km_names.py");
        let Ok(src) = std::fs::read_to_string(p) else {
            eprintln!("sim/gen_km_names.py not found; skipping");
            return;
        };
        for n in USED {
            assert!(src.contains(&format!("\"{n}\": (")), "km.{n} is not in sim/gen_km_names.py");
        }
    }

    #[test]
    fn text() {
        assert_eq!(mv(-3, 12), "km.move(-3,12)\r\n");
        assert_eq!(button(1, true), "km.right(1)\r\n");
        assert_eq!(echo(true), "km.echo(1)\r\n");
        assert_eq!(button_index("middle"), Some(2));
        assert_eq!(button_index("4"), Some(4));
        assert_eq!(button_index("9"), None);
    }
}
