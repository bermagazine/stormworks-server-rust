use super::plan::chips_in;
use super::*;

/// A microprocessor on a bench: with slots of its own, as a vehicle would
/// give it.
struct Bench {
    chip: Chip,
    bools: Vec<bool>,
    numbers: Vec<f32>,
    composites: Vec<Composite>,
}

impl Bench {
    fn of(definition: &str) -> Bench {
        let plan = chips_in(definition).unwrap().remove(0);
        let chip = Chip::new(&plan);
        let [bools, numbers, composites] = chip.slot_counts();
        Bench { chip, bools: vec![false; bools], numbers: vec![0.0; numbers], composites: vec![Composite::default(); composites] }
    }

    fn tick(&mut self) -> bool {
        self.chip.tick(&mut self.bools, &mut self.numbers, &mut self.composites)
    }

    /// The `n`-th on/off output, number output, composite output.
    fn b(&self, n: usize) -> bool {
        self.bools[self.chip.wires[0].slots.1 as usize + n]
    }

    fn f(&self, n: usize) -> f32 {
        self.numbers[self.chip.wires[1].slots.1 as usize + n]
    }

    fn c(&self, n: usize) -> Composite {
        self.composites[self.chip.wires[2].slots.1 as usize + n]
    }

    /// The on/off outputs after one more tick.
    fn next(&mut self) -> Vec<bool> {
        self.tick();
        self.bools[self.chip.wires[0].slots.1 as usize..].to_vec()
    }
}

/// A microprocessor with a node for each of `nodes` and the parts given.
/// A node is `bi`, `fi` or `ci` - on/off, a number or a composite coming
/// in - or `bo=7`, `fo=7`, `co=7.1`: going out, from part 7 (its second
/// output). The nodes' connections have the ids 1, 2, 3 in their order.
fn bench(nodes: &[&str], parts: &[String]) -> Bench {
    Bench::of(&bench_text(nodes, parts))
}

/// The definition [`bench`] puts on its bench.
fn bench_text(nodes: &[&str], parts: &[String]) -> String {
    let mut text = format!("<microprocessor_definition width=\"{}\" length=\"1\"><nodes>", nodes.len());
    let mut bridges = String::new();
    for (at, node) in nodes.iter().enumerate() {
        let kind = ["b", "f", "", "", "", "c"].iter().position(|k| *k == &node[..1]).unwrap();
        let (gives, from) = (&node[1..2] == "o", node.get(3..).unwrap_or("0"));
        let (from, output) = from.split_once('.').unwrap_or((from, "0"));
        let id = at + 1;
        text += &format!("<n id=\"{id}\" component_id=\"{id}\"><node mode=\"{}\" type=\"{kind}\"><position x=\"{at}\"/></node></n>", u8::from(!gives));
        let bridge = [0, 2, 0, 0, 0, 4][kind] + usize::from(gives);
        bridges += &format!("<c type=\"{bridge}\"><object id=\"{id}\"><in1 component_id=\"{from}\" node_index=\"{output}\"/></object></c>");
    }
    text += &format!("</nodes><group><components>{}</components><components_bridge>{bridges}</components_bridge></group></microprocessor_definition>", parts.concat());
    text
}

/// A part: its type, id, attributes, what its inputs are wired to in
/// their order (0 for nothing), and what else is inside it.
fn part(kind: u32, id: u32, attributes: &str, inputs: &[u32], more: &str) -> String {
    let mut text = format!("<c type=\"{kind}\"><object id=\"{id}\" {attributes}>");
    for (n, from) in inputs.iter().enumerate().filter(|(_, from)| **from != 0) {
        text += &format!("<in{} component_id=\"{from}\"/>", n + 1);
    }
    text + more + "</object></c>"
}

fn plain(kind: u32, id: u32, inputs: &[u32]) -> String {
    part(kind, id, "", inputs, "")
}

fn signal(bools: u32, numbers: &[(usize, f32)]) -> Composite {
    let mut signal = Composite { bools, ..Composite::default() };
    for (channel, value) in numbers {
        signal.numbers[*channel] = *value;
    }
    signal
}

#[test]
fn a_value_takes_a_tick_for_each_part_after_the_first() {
    // Wired straight through, a value is out in the tick it comes in.
    let mut wire = bench(&["bi", "bo=1"], &[]);
    wire.bools[0] = true;
    assert!(wire.tick() && wire.b(0));
    assert!(!wire.tick() && wire.b(0));
    // Through one part too.
    let mut one = bench(&["bi", "bo=10"], &[plain(0, 10, &[1])]);
    assert_eq!(one.next(), [true]);
    one.bools[0] = true;
    assert_eq!(one.next(), [false]);
    assert!(!one.tick());
    // Through two it is a tick late, through three two ticks - whichever
    // way round the parts are in the document.
    let two = [plain(0, 10, &[1]), plain(0, 11, &[10])];
    let three = [plain(0, 10, &[1]), plain(0, 11, &[10]), plain(0, 12, &[11])];
    for (parts, last, delay) in [(&two[..], 11, 1), (&three[..], 12, 2)] {
        let turned: Vec<String> = parts.iter().rev().cloned().collect();
        for parts in [parts, &turned[..]] {
            let mut chain = bench(&["bi", &format!("bo={last}")], parts);
            // Settled with nothing coming in.
            (0..4).for_each(|_| _ = chain.tick());
            let settled = chain.b(0);
            assert_eq!(settled, delay == 2);
            chain.bools[0] = true;
            let seen: Vec<bool> = (0..4).map(|_| chain.next()[0] != settled).collect();
            assert_eq!(seen, (0..4).map(|tick| tick >= delay).collect::<Vec<_>>(), "{delay}");
        }
    }
    // A part wired to itself sees what it gave the tick before.
    let mut ring = bench(&["bo=10"], &[plain(0, 10, &[10])]);
    assert_eq!((0..4).map(|_| ring.next()[0]).collect::<Vec<_>>(), [true, false, true, false]);
}

#[test]
fn an_input_takes_only_from_what_it_can_be_wired_to() {
    // Nothing named, an id nobody has, an output the part does not have,
    // a number where on/off is wanted, an input that is switched off:
    // each stays what it was, off, and the "not" behind it is on.
    let parts = [
        plain(0, 10, &[0]),
        plain(0, 11, &[77]),
        "<c><object id=\"12\"><in1 component_id=\"1\" node_index=\"1\"/></object></c>".to_owned(),
        plain(0, 13, &[2]),
        "<c><object id=\"14\"><in1 component_id=\"1\" disabled=\"true\"/></object></c>".to_owned(),
        plain(0, 15, &[1]),
        // Of two parts with one id the first counts, and a part before
        // a connection.
        plain(16, 20, &[]),
        plain(0, 20, &[0]),
        plain(0, 16, &[20]),
        plain(16, 3, &[]),
        plain(1, 17, &[3, 1]),
        // The second output of a part: the divider's "by nothing".
        plain(9, 21, &[2, 0]),
        "<c><object id=\"18\"><in1 component_id=\"21\" node_index=\"1\"/></object></c>".to_owned(),
    ];
    // The third node's connection has the id of the part that is "on":
    // the "and" takes from the part, and so follows the first input.
    let mut b = bench(&["bi", "fi", "bi", "bo=10", "bo=11", "bo=12", "bo=13", "bo=14", "bo=15", "bo=16", "bo=17", "bo=18"], &parts);
    b.bools[0] = true;
    b.numbers[0] = 1.0;
    b.tick();
    // The last three are a tick behind what feeds them.
    assert_eq!(b.next(), [true, true, true, true, true, false, false, true, false]);
    b.bools[0] = false;
    b.tick();
    assert_eq!(b.next(), [true, true, true, true, true, true, false, false, false]);
}

#[test]
fn gates_do_what_their_names_say() {
    let parts: Vec<String> = (0..6).map(|kind| plain(kind, 10 + kind, &[1, 2])).collect();
    let mut b = bench(&["bi", "bi", "bo=10", "bo=11", "bo=12", "bo=13", "bo=14", "bo=15"], &parts);
    for (x, y) in [(false, false), (true, false), (false, true), (true, true)] {
        (b.bools[0], b.bools[1]) = (x, y);
        assert_eq!(b.next(), [!x, x && y, x || y, x != y, !(x && y), !(x || y)], "{x} {y}");
    }
}

#[test]
fn arithmetic_and_comparisons_work_in_single_precision_with_the_originals_guards() {
    let parts = [
        plain(6, 10, &[1, 2]),
        plain(7, 11, &[1, 2]),
        plain(8, 12, &[1, 2]),
        plain(9, 13, &[1, 2]),
        plain(38, 14, &[1, 2]),
        plain(14, 15, &[1]),
        part(11, 16, "", &[1], "<min text=\"-1\" value=\"-1\"/><max text=\"2\" value=\"2\"/>"),
        // Ends the wrong way round are taken the right way round.
        part(12, 17, "", &[1], "<min text=\"3\" value=\"3\"/><max text=\"1\" value=\"1\"/>"),
        plain(17, 18, &[1, 2]),
        plain(18, 19, &[1, 2]),
        part(42, 20, "", &[1, 2], "<e text=\"0.5\" value=\"0.5\"/>"),
        part(15, 21, "", &[], "<n text=\"710\" value=\"710\"/>"),
        plain(35, 22, &[1]),
        part(42, 23, "", &[1, 1], "<e text=\"0\"/>"),
    ];
    let nodes = [
        "fi", "fi", "fo=10", "fo=11", "fo=12", "fo=13", "bo=13.1", "fo=14", "fo=15", "fo=16", "bo=17", "bo=18", "bo=19", "bo=20", "fo=21", "fo=22",
        "bo=23",
    ];
    let mut b = bench(&nodes, &parts);
    let mut step = |x: f32, y: f32| {
        (b.numbers[0], b.numbers[1]) = (x, y);
        b.tick();
        // Sum, difference, product, quotient, remainder, size, clamped,
        // the constant, the difference to the tick before; then: by
        // nothing, within, greater, less, equal, equal with no margin.
        ((0..9).map(|n| b.f(n)).collect::<Vec<_>>(), (0..6).map(|n| b.b(n)).collect::<Vec<_>>())
    };
    assert_eq!(step(7.0, 2.0), (vec![9.0, 5.0, 14.0, 3.5, 1.0, 7.0, 2.0, 710.0, 0.0], vec![false, false, true, false, false, false]));
    // Divided by nothing is nothing, and says so; so is the remainder.
    assert_eq!(step(-2.5, 0.0), (vec![-2.5, -2.5, 0.0, 0.0, 0.0, 2.5, -1.0, 710.0, -9.5], vec![true, false, false, true, false, false]));
    assert_eq!(step(2.0, 2.25), (vec![4.25, -0.25, 4.5, 2.0 / 2.25, 2.0, 2.0, 2.0, 710.0, 4.5], vec![false, true, false, true, true, false]));
    // Original type 12 compares inclusively with the sorted limits
    // (`sub_140288010`). One ULP outside either end is false.
    assert!(step(1.0, 0.0).1[1]);
    assert!(step(3.0, 0.0).1[1]);
    assert!(!step(f32::from_bits(1.0f32.to_bits() - 1), 0.0).1[1]);
    assert!(!step(f32::from_bits(3.0f32.to_bits() + 1), 0.0).1[1]);
    assert_eq!(step(-7.0, 1e-7).0[3..5], [0.0, 0.0]);
    assert_eq!(step(-7.0, 2.0).0[3..5], [-3.5, -1.0]);
    // What is not a number is clamped to the lower end, is within
    // nothing, and is neither greater nor less.
    let (numbers, bools) = step(f32::NAN, 1.0);
    assert!(numbers[0].is_nan() && numbers[8].is_nan());
    assert_eq!((numbers[6], bools), (-1.0, vec![false, false, false, false, false, false]));
    let (numbers, bools) = step(1.0, f32::NAN);
    assert_eq!((numbers[3], numbers[4], bools[0]), (0.0, 0.0, true));
}

#[test]
fn function_blocks_run_their_expressions_and_leave_alone_what_is_none() {
    let e = |text: &str| format!("e=\"{}\"", crate::classes::escape(text));
    let parts = [
        part(10, 10, &e("clamp(x+y/100,-1,1)"), &[1, 2, 3], ""),
        part(36, 11, &e("x+y*z-w+d"), &[1, 2, 3, 1, 0, 0, 0, 2], ""),
        part(45, 12, &e("x*2+1"), &[1], ""),
        part(46, 13, &e("(x&!y)|(!x&y)"), &[4, 5], ""),
        part(47, 14, &e("x&!d"), &[4, 0, 0, 0, 0, 0, 0, 5], ""),
        part(45, 15, &e("SIN(X)"), &[1], ""),
        part(45, 16, &e("0.2"), &[], ""),
        part(45, 17, "", &[1], ""),
        part(46, 18, &e("x|true"), &[], ""),
    ];
    let mut b = bench(&["fi", "fi", "fi", "bi", "bi", "fo=10", "fo=11", "fo=12", "bo=13", "bo=14", "fo=15", "fo=16", "fo=17", "bo=18"], &parts);
    // An expression is run once when the microprocessor is built, with
    // nothing coming in.
    let built: Vec<f32> = b.chip.numbers.clone();
    assert!(built.contains(&1.0) && built.contains(&0.2) && b.chip.bools.contains(&true));
    b.numbers[..3].copy_from_slice(&[0.5, 25.0, 3.0]);
    b.bools[0] = true;
    b.tick();
    assert_eq!((0..6).map(|n| b.f(n)).collect::<Vec<_>>(), [0.75, 0.5 + 75.0 - 0.5 + 25.0, 2.0, 0.0, 0.2, 0.0]);
    assert_eq!((0..3).map(|n| b.b(n)).collect::<Vec<_>>(), [true, true, true]);
    b.numbers[0] = -3.0;
    b.bools[1] = true;
    b.tick();
    assert_eq!((b.f(0), b.f(1), b.f(2), b.b(0), b.b(1)), (-1.0, -3.0 + 75.0 + 3.0 + 25.0, -5.0, false, false));
    // Which of them are expressions.
    let compiled: Vec<bool> = b
        .chip
        .parts
        .iter()
        .filter_map(|p| match p.block {
            Block::Function3 { len, .. } | Block::Function8 { len, .. } | Block::Function1 { len, .. } | Block::FunctionBool { len, .. } => Some(len > 0),
            _ => None,
        })
        .collect();
    assert_eq!(compiled, [true, true, true, true, true, false, true, false, true]);
}

#[test]
fn the_function_of_three_inputs_works_only_when_an_input_changes() {
    let mut b = bench(&["fi", "fi", "fi", "fo=10"], &[part(10, 10, "e=\"x+y+z+1\"", &[1, 2, 3], "")]);
    // What it last worked on is kept in its state: nothing yet.
    let first = b.chip.parts[0].f as usize;
    assert_eq!(b.chip.numbers[first..first + 7], [0.0, 0.0, 0.0, 1.0, f32::MAX, f32::MAX, f32::MAX]);
    b.tick();
    assert_eq!(b.chip.numbers[first..first + 7], [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]);
    // Its output is its own to change: put to something else, it stays
    // that until an input moves.
    b.chip.numbers[first + 3] = 50.0;
    b.tick();
    assert_eq!(b.f(0), 50.0);
    b.numbers[1] = 2.0;
    b.tick();
    assert_eq!((b.f(0), b.chip.numbers[first + 5]), (3.0, 2.0));
    // An input that is no number is new every tick.
    b.numbers[2] = f32::NAN;
    b.tick();
    b.chip.numbers[first + 3] = 50.0;
    b.tick();
    assert!(b.f(0).is_nan());
}

#[test]
fn a_capacitor_charges_and_discharges_by_the_tick() {
    // A twentieth of a second to charge - three ticks - and a tenth, six
    // ticks, to discharge.
    let mut b = bench(&["bi", "bo=10"], &[part(26, 10, "ct=\"0.05\" dt=\"0.1\"", &[1], "")]);
    let mut run = |input: bool, ticks: usize| -> Vec<u8> {
        b.bools[0] = input;
        (0..ticks).map(|_| u8::from(b.next()[0])).collect()
    };
    assert_eq!(run(true, 5), [0, 0, 0, 1, 1]);
    assert_eq!(run(false, 8), [1, 1, 1, 1, 1, 1, 0, 0]);
    // On for too short a time, nothing is left of it.
    assert_eq!(run(true, 2), [0, 0]);
    assert_eq!(run(false, 1), [0]);
    assert_eq!(run(true, 4), [0, 0, 0, 1]);
    // Off for less than it takes to discharge, it stays on.
    assert_eq!(run(false, 5), [1, 1, 1, 1, 1]);
    assert_eq!(run(true, 2), [1, 1]);
    // With no time to charge it is on in the same tick, and with none to
    // discharge off in the same.
    let mut b = bench(&["bi", "bo=10"], &[part(26, 10, "ct=\"0\" dt=\"0\"", &[1], "")]);
    b.bools[0] = true;
    assert_eq!(b.next(), [true]);
    b.bools[0] = false;
    assert_eq!(b.next(), [false]);
}

#[test]
fn a_negative_capacitor_threshold_matches_the_wrapped_counter() {
    let mut b = bench(&["bi", "bo=10"], &[part(26, 10, r#"ct="-1""#, &[1], "")]);
    b.bools[0] = true;
    assert_eq!(b.next(), [false]);
    // The original compares the signed 32-bit counter to trunc(ct * 60).
    // A counter already at the negative threshold therefore matches now.
    b.chip.words[0] = (-60i32) as u32;
    assert_eq!(b.next(), [true]);
    assert_eq!(b.chip.words[0], (-59i32) as u32);
}

#[test]
fn a_blinker_is_on_and_off_by_its_two_times() {
    // Three ticks on and three off: the first round is three on and four
    // off, every later one two on and four off.
    let mut b = bench(&["bi", "bo=10"], &[part(27, 10, "on=\"0.05\" off=\"0.05\"", &[1], "")]);
    b.bools[0] = true;
    let seen: String = (0..19).map(|_| if b.next()[0] { '1' } else { '.' }).collect();
    assert_eq!(seen, "111....11....11....");
    // Switched off it is off, and begins anew when switched on.
    b.bools[0] = false;
    assert_eq!(b.next(), [false]);
    b.bools[0] = true;
    let seen: String = (0..8).map(|_| if b.next()[0] { '1' } else { '.' }).collect();
    assert_eq!(seen, "111....1");
}

#[test]
fn a_blinker_uses_the_original_float_to_signed_int_conversion() {
    let mut b = bench(
        &["bi", "bo=10"],
        &[part(27, 10, r#"on="35791398" off="0""#, &[1], "")],
    );
    b.bools[0] = true;
    assert_eq!(b.next(), [true]);
    assert_eq!(b.chip.words[0], 1);

    // f32(35,791,398) * f32(60) is 2^31 + 256. The original's
    // cvttss2si path yields INT_MIN, then stores those bits as u32.
    b.chip.words[0] = 0x8000_0000;
    assert_eq!(b.next(), [false]);
    assert_eq!(b.chip.words[0], 1);

    let mut b = bench(
        &["bi", "bo=10"],
        &[part(27, 10, r#"on="0" off="35791398""#, &[1], "")],
    );
    b.bools[0] = true;
    assert_eq!(b.next(), [false]);
    b.chip.words[0] = 0x8000_0000;
    assert_eq!(b.next(), [false]);
    assert_eq!(b.chip.words[0], 1);
}

#[test]
fn timers_count_ticks_or_sixtieths_and_compare_with_their_input() {
    // On after the time, off before it, and the two that keep their
    // time; the first counts seconds, the others ticks.
    let parts = [
        plain(49, 10, &[1, 3]),
        part(50, 11, "u=\"1\"", &[1, 2], ""),
        part(51, 12, "u=\"1\"", &[1, 2, 4], ""),
        part(52, 13, "u=\"1\"", &[1, 2, 4], ""),
        part(49, 14, "u=\"1\"", &[1, 2], ""),
    ];
    let mut b = bench(&["bi", "fi", "fi", "bi", "bo=10", "bo=11", "bo=12", "bo=13", "bo=14"], &parts);
    (b.numbers[0], b.numbers[1]) = (3.0, 0.04);
    let mut run = |input: bool, reset: bool, ticks: usize| -> Vec<String> {
        (b.bools[0], b.bools[1]) = (input, reset);
        (0..ticks).map(|_| b.next().iter().map(|on| if *on { '1' } else { '.' }).collect()).collect()
    };
    assert_eq!(run(true, false, 4), [".1.1.", ".1.1.", "1.1.1", "1.1.1"]);
    assert_eq!(run(false, false, 2), [".....", "....."]);
    // The plain ones begin anew; the others have kept their three ticks.
    assert_eq!(run(true, false, 2), [".11..", ".11.."]);
    assert_eq!(run(false, false, 1), ["....."]);
    // Reset, they forget - after the tick it is seen in.
    assert_eq!(run(true, true, 2), [".11..", ".1.1."]);
    assert_eq!(run(true, false, 3), ["1..11", "1..11", "1.1.1"]);
    // Two of the "on after" ticks short, with the input off in between:
    // the plain one never gets there, the one that keeps its time does.
    run(false, true, 1);
    let mut on = Vec::new();
    for _ in 0..3 {
        on.extend(run(true, false, 2));
        on.extend(run(false, false, 1));
    }
    let kept: String = on.iter().map(|tick| &tick[2..3]).collect();
    let plain: String = on.iter().map(|tick| &tick[4..5]).collect();
    assert_eq!((kept.as_str(), plain.as_str()), ("...11.11.", "........."));
}

#[test]
fn a_timer_keeps_its_output_while_its_time_is_no_number() {
    let parts = [part(49, 10, "u=\"1\"", &[1, 2], ""), part(50, 11, "u=\"1\"", &[1, 2], "")];
    let mut b = bench(&["bi", "fi", "bo=10", "bo=11"], &parts);
    (b.bools[0], b.numbers[0]) = (true, f32::NAN);
    assert_eq!(b.next(), [false, true]);
    assert_eq!(b.next(), [false, true]);
    // Once on, "on after" stays on though the time is made longer;
    // "off after" is on again.
    b.numbers[0] = 1.0;
    assert_eq!(b.next(), [true, false]);
    b.numbers[0] = 100.0;
    assert_eq!(b.next(), [true, true]);
    // The decompiled TON uses the ordered greater-or-equal comparison.
    // With NaN the comparison is false, so an already-on output stays on;
    // TOF also stays on because it writes the input before that comparison.
    b.numbers[0] = f32::NAN;
    assert_eq!(b.next(), [true, true]);
}

#[test]
fn pulses_toggles_and_latches_follow_the_changes_of_their_inputs() {
    let parts = [
        plain(48, 10, &[1]),
        part(48, 11, "m=\"0\"", &[1], ""),
        part(48, 12, "m=\"2\"", &[1], ""),
        plain(28, 13, &[1]),
        plain(24, 14, &[1, 2]),
        plain(25, 15, &[1, 2]),
    ];
    let mut b = bench(&["bi", "bi", "bo=10", "bo=11", "bo=12", "bo=13", "bo=14", "bo=14.1", "bo=15", "bo=15.1"], &parts);
    let mut run = |x: bool, y: bool| -> String {
        (b.bools[0], b.bools[1]) = (x, y);
        b.next().iter().map(|on| if *on { '1' } else { '.' }).collect()
    };
    // Rising, falling, any; toggle; latch and its opposite; flip-flop
    // and its opposite.
    assert_eq!(run(false, false), ".....1.1");
    assert_eq!(run(true, false), "1.111.1.");
    assert_eq!(run(true, false), "...11.1.");
    assert_eq!(run(false, false), ".1111.1.");
    assert_eq!(run(false, false), "...11.1.");
    // The second input resets the latch and the flip-flop.
    assert_eq!(run(false, true), "...1.1.1");
    // Both on: the latch stays reset, the flip-flop turns over - once,
    // not every tick.
    assert_eq!(run(true, true), "1.1..11.");
    assert_eq!(run(true, true), ".....11.");
    // Reset let go with set still on: that is a change, and sets.
    assert_eq!(run(true, false), "....1.1.");
    assert_eq!(run(true, true), ".....1.1");
    assert_eq!(run(false, true), ".11..1.1");
    assert_eq!(run(true, true), "1.11.11.");
}

#[test]
fn a_memory_register_without_a_saved_content_begins_at_0() {
    let mut b = bench(&["bi", "bi", "fi", "fo=10"], &[part(13, 10, "", &[1, 2, 3], "<r text=\"5\" value=\"5\"/>")]);
    b.tick();
    assert_eq!(b.f(0), 0.0);
}

#[test]
fn a_memory_register_keeps_what_it_is_given() {
    let mut b = bench(&["bi", "bi", "fi", "fo=10"], &[part(13, 10, "memory=\"7\"", &[1, 2, 3], "<r text=\"5\" value=\"5\"/>")]);
    let mut run = |set: bool, reset: bool, number: f32| {
        (b.bools[0], b.bools[1], b.numbers[0]) = (set, reset, number);
        b.tick();
        b.f(0)
    };
    // It begins with what it held when it was saved, not its reset value
    // (the original's start shows `memory` and does not reset).
    assert_eq!(run(false, false, 2.5), 7.0);
    assert_eq!(run(true, false, 2.5), 2.5);
    assert_eq!(run(false, false, 9.0), 2.5);
    assert_eq!(run(true, false, 9.0), 9.0);
    // Reset wins over set.
    assert_eq!(run(true, true, 1.0), 5.0);
    assert_eq!(run(false, false, 1.0), 5.0);
}

#[test]
fn a_counter_goes_up_and_down_and_stays_within_its_ends() {
    let settings = "<r text=\"1\" value=\"1\"/><i text=\"0.5\" value=\"0.5\"/><min text=\"0\"/><max text=\"2\" value=\"2\"/>";
    let parts = [part(37, 10, "m=\"1\"", &[1, 2, 3], settings), part(37, 11, "", &[1, 2, 3], settings)];
    let mut b = bench(&["bi", "bi", "bi", "fo=10", "fo=11"], &parts);
    let mut run = |up: bool, down: bool, reset: bool| {
        b.bools[..3].copy_from_slice(&[up, down, reset]);
        b.tick();
        (b.f(0), b.f(1))
    };
    // It begins with its reset value, and counts every tick an input is
    // on; the first of the two is kept between 0 and 2.
    assert_eq!(run(false, false, false), (1.0, 1.0));
    assert_eq!(run(true, false, false), (1.5, 1.5));
    assert_eq!(run(true, false, false), (2.0, 2.0));
    assert_eq!(run(true, false, false), (2.0, 2.5));
    // Up wins over down, reset over both.
    assert_eq!(run(true, true, false), (2.0, 3.0));
    assert_eq!(run(false, true, false), (1.5, 2.5));
    assert_eq!(run(true, true, true), (1.0, 1.0));
    for _ in 0..4 {
        run(false, true, false);
    }
    assert_eq!(run(false, true, false), (0.0, -1.5));
}

#[test]
fn both_controllers_sum_the_error_and_take_its_change_per_tick() {
    let gains = "<kp text=\"2\" value=\"2\"/><ki text=\"0.5\" value=\"0.5\"/><kd text=\"1\" value=\"1\"/>";
    let parts = [part(23, 10, "", &[1, 2, 6], gains), plain(39, 11, &[1, 2, 3, 4, 5, 6])];
    let mut b = bench(&["fi", "fi", "fi", "fi", "fi", "bi", "fo=10", "fo=11"], &parts);
    b.numbers[2..5].copy_from_slice(&[2.0, 0.5, 1.0]);
    let mut run = |setpoint: f32, value: f32, active: bool| {
        (b.numbers[0], b.numbers[1], b.bools[0]) = (setpoint, value, active);
        b.tick();
        assert_eq!(b.f(0), b.f(1));
        b.f(0)
    };
    assert_eq!(run(10.0, 4.0, false), 0.0);
    // Error 6: its sum 6, no change yet.
    assert_eq!(run(10.0, 4.0, true), 6.0 * 0.5 + 6.0 * 2.0);
    // Error 3: the sum 9, the change -3.
    assert_eq!(run(10.0, 7.0, true), (9.0 * 0.5 + 3.0 * 2.0) - 3.0);
    assert_eq!(run(10.0, 7.0, true), 12.0 * 0.5 + 3.0 * 2.0);
    // Switched off it forgets everything.
    assert_eq!(run(10.0, 7.0, false), 0.0);
    assert_eq!(run(10.0, 9.0, true), 0.5 + 2.0);
}

#[test]
fn composites_are_read_and_written_by_channel() {
    let parts = [
        part(29, 10, "i=\"2\"", &[1], ""),
        part(31, 11, "i=\"30\"", &[1], ""),
        // The channel as an input says: counted from 1, rounded.
        part(31, 12, "i=\"-1\"", &[1, 2], ""),
        part(29, 13, "i=\"-1\"", &[1, 2], ""),
        part(30, 14, "i=\"5\"", &[1, 3], ""),
        // A single writer has no such input: -1 is the last channel.
        part(32, 15, "i=\"-1\"", &[1, 4], ""),
        // A channel beyond the last is the last, for a reader.
        part(31, 16, "i=\"99\"", &[1], ""),
        plain(53, 17, &[14, 15, 3]),
    ];
    let mut b = bench(&["ci", "fi", "bi", "fi", "bo=10", "fo=11", "fo=12", "bo=13", "co=14", "co=15", "fo=16", "co=17"], &parts);
    let coming = signal(0b100 | 1 << 31, &[(0, 1.5), (2, 7.0), (30, -4.0), (31, 8.0)]);
    b.composites[0] = coming;
    (b.numbers[0], b.numbers[1], b.bools[0]) = (3.4, 0.25, true);
    b.tick();
    assert_eq!((b.b(0), b.f(0), b.f(1), b.b(1), b.f(2)), (true, -4.0, 7.0, true, 8.0));
    assert_eq!(b.c(0), Composite { bools: coming.bools | 1 << 5, ..coming });
    assert_eq!(b.c(1), signal(coming.bools, &[(0, 1.5), (2, 7.0), (30, -4.0), (31, 0.25)]));
    // The switchbox is a tick behind the two writers it chooses from.
    b.tick();
    assert_eq!(b.c(2), b.c(0));
    b.bools[0] = false;
    b.tick();
    assert_eq!(b.c(0), coming);
    b.tick();
    assert_eq!(b.c(2), b.c(1));
    // What the channel input makes of numbers: below 1.5 the first,
    // above 32 and what is no number the last.
    for (told, channel) in [(0.0, 0), (1.49, 0), (1.5, 1), (-80.0, 0), (31.6, 31), (40.0, 31), (f32::NAN, 31), (f32::INFINITY, 31), (-1e30, 31)] {
        let mut numbered = Composite::default();
        numbered.numbers = std::array::from_fn(|n| n as f32);
        numbered.bools = 1 << channel;
        (b.composites[0], b.numbers[0]) = (numbered, told);
        b.tick();
        assert_eq!((b.f(1), b.b(1)), (channel as f32, true), "{told}");
    }
}

#[test]
fn the_large_writers_write_only_the_inputs_that_are_wired() {
    let large = |kind: u32, id: u32, attributes: &str, inputs: &str| format!("<c type=\"{kind}\"><object id=\"{id}\" {attributes}>{inputs}</object></c>");
    let from = |name: &str, id: u32| format!("<{name} component_id=\"{id}\"/>");
    let parts = [
        // Two numbers from channel 31 on: the second goes round to the
        // first channel.
        large(40, 10, "count=\"2\" offset=\"30\"", &[from("inc", 1), from("in1", 2), from("in2", 3)].concat()),
        large(40, 11, "count=\"2\" offset=\"31\"", &[from("inc", 1), from("in1", 2), from("in2", 3)].concat()),
        // Three switches from the channel an input names; the second is
        // wired to nothing and leaves what passes through alone, as does
        // the fourth, which the part does not have.
        large(41, 12, "count=\"3\" offset=\"-1\"", &[from("inc", 1), from("in1", 4), from("in3", 4), from("in4", 4), from("inoff", 3)].concat()),
        // Nothing passed through, all 32 there, one wired.
        large(40, 13, "", &from("in32", 2)),
        // An offset beyond the last channel is the last.
        large(41, 14, "count=\"1\" offset=\"99\"", &from("in1", 4)),
    ];
    let mut b = bench(&["ci", "fi", "fi", "bi", "co=10", "co=11", "co=12", "co=13", "co=14"], &parts);
    let coming = signal(0b0110, &[(0, 1.0), (30, 3.0), (31, 4.0)]);
    b.composites[0] = coming;
    (b.numbers[0], b.numbers[1], b.bools[0]) = (0.5, 2.0, true);
    b.tick();
    assert_eq!(b.c(0), signal(0b0110, &[(0, 1.0), (30, 0.5), (31, 2.0)]));
    assert_eq!(b.c(1), signal(0b0110, &[(0, 2.0), (30, 3.0), (31, 0.5)]));
    // Channels 2 and 4 set, 3 left as it came.
    assert_eq!(b.c(2), Composite { bools: 0b1110, ..coming });
    assert_eq!(b.c(3), signal(0, &[(31, 0.5)]));
    assert_eq!(b.c(4), signal(1 << 31, &[]));
    b.bools[0] = false;
    b.tick();
    assert_eq!((b.c(2).bools, b.c(4).bools), (0b0100, 0));
}

#[test]
fn junctions_switchboxes_and_the_two_that_turn_numbers_into_bits() {
    let parts = [plain(21, 10, &[1, 3]), plain(22, 11, &[1, 2, 3]), plain(54, 12, &[1]), plain(55, 13, &[12])];
    let mut b = bench(&["fi", "fi", "bi", "fo=10", "fo=10.1", "fo=11", "co=12", "fo=13"], &parts);
    (b.numbers[0], b.numbers[1]) = (1.0, 9.0);
    b.tick();
    assert_eq!((b.f(0), b.f(1), b.f(2)), (0.0, 1.0, 9.0));
    // The bits a number is kept in: 1 is not channel 1.
    assert_eq!(b.c(0), signal(0x3F80_0000, &[]));
    b.bools[0] = true;
    b.tick();
    assert_eq!((b.f(0), b.f(1), b.f(2), b.f(3)), (1.0, 0.0, 1.0, 1.0));
    b.numbers[0] = -0.0;
    b.tick();
    b.tick();
    assert_eq!((b.c(0).bools, b.f(3).to_bits()), (1 << 31, 1 << 31));
}

#[test]
fn what_a_builder_sets_comes_out_of_the_property_parts() {
    let parts = [
        part(19, 10, "name=\"Idle RPS\"", &[], "<min text=\"4\" value=\"4\"/><max text=\"20\" value=\"20\"/><v text=\"26\" value=\"26\"/>"),
        part(20, 11, "name=\"Convert To\" v=\"9\" i=\"1\"", &[], "<items><i l=\"Pass\"><v text=\"1\" value=\"1\"/></i><i l=\"Knots\"><v value=\"1.94384\"/></i></items>"),
        part(33, 12, "n=\"Armed\" v=\"true\"", &[], ""),
        part(34, 13, "n=\"Gain\"", &[], "<v text=\"2.5\" value=\"2.5\"/>"),
        part(58, 14, "n=\"Name\" v=\"pump\"", &[], ""),
        part(16, 15, "", &[], ""),
    ];
    let mut b = bench(&["fo=10", "fo=11", "bo=12", "fo=13", "bo=15"], &parts);
    assert!(b.tick());
    assert_eq!((b.f(0), b.f(1), b.b(0), b.f(2), b.b(1)), (20.0, 1.94384, true, 2.5, true));
    assert!(!b.tick());
}

#[test]
fn connections_follow_the_order_of_the_nodes() {
    // Two numbers in, whose connections are the other way round in the
    // document, and one out; a node whose connection is not there, one
    // that names none, and one off the microprocessor.
    let node = |id: u32, bridge: u32, mode: u32, kind: u32, x: u32| {
        format!("<n id=\"{id}\" component_id=\"{bridge}\"><node mode=\"{mode}\" type=\"{kind}\"><position x=\"{x}\"/></node></n>")
    };
    let bridge = |kind: u32, id: u32, from: u32| format!("<c type=\"{kind}\"><object id=\"{id}\"><in1 component_id=\"{from}\"/></object></c>");
    let text = format!(
        "<microprocessor_definition width=\"6\" length=\"1\"><nodes>{}</nodes><group><components>{}</components>\
         <components_bridge>{}</components_bridge></group></microprocessor_definition>",
        [node(1, 5, 1, 1, 0), node(2, 4, 1, 1, 1), node(3, 6, 0, 1, 2), node(4, 99, 0, 1, 3), node(5, 0, 1, 1, 4), node(6, 7, 0, 1, 6), node(7, 8, 0, 1, 5)]
            .concat(),
        plain(7, 10, &[5, 4]),
        [bridge(2, 4, 0), bridge(2, 5, 0), bridge(3, 6, 10), bridge(3, 7, 10), bridge(3, 8, 10)].concat(),
    );
    let mut b = Bench::of(&text);
    // Three take a number - the third wired to nothing inside - and
    // three give one; the node off the microprocessor has no slot.
    assert_eq!(b.chip.slot_counts(), [0, 6, 0]);
    let slots: Vec<(bool, i32)> = b.chip.slots().iter().map(|s| (s.is_output, s.position[0])).collect();
    assert_eq!(slots, [(false, 0), (false, 1), (false, 4), (true, 2), (true, 3), (true, 5)]);
    b.numbers[..3].copy_from_slice(&[1.0, 3.0, 100.0]);
    b.tick();
    // The first slot is the first node's, whose connection is the
    // second: 1 - 3. Slots are handed to connections by count, as the
    // original does it: the node whose connection is not there does not
    // count, so the last node's connection has that node's slot, and the
    // last slot has none.
    assert_eq!(b.numbers, [1.0, 3.0, 100.0, -2.0, -2.0, 0.0]);
}

#[test]
fn a_connection_of_another_kind_than_its_node_counts_by_its_own_kind() {
    // An on/off node first, whose connection carries numbers: it takes
    // the first number slot that gives, which is the second node's; the
    // second node's connection gets the next, and there is none.
    let text = "<microprocessor_definition width=\"3\" length=\"1\"><nodes>\
        <n id=\"1\" component_id=\"1\"><node/></n><n id=\"2\" component_id=\"2\"><node type=\"1\"><position x=\"1\"/></node></n></nodes>\
        <group><components><c type=\"15\"><object id=\"10\"><n value=\"4\"/></object></c><c type=\"15\"><object id=\"11\"><n value=\"9\"/></object></c>\
        </components><components_bridge><c type=\"3\"><object id=\"1\"><in1 component_id=\"10\"/></object></c>\
        <c type=\"3\"><object id=\"2\"><in1 component_id=\"11\"/></object></c></components_bridge></group></microprocessor_definition>";
    let mut b = Bench::of(text);
    assert_eq!(b.chip.slot_counts(), [1, 1, 0]);
    b.tick();
    assert_eq!((b.bools[0], b.numbers[0]), (false, 4.0));
}

const DOUBLER: &str = "gain = property.getNumber('Gain')\n\
    function onTick()\n\
      output.setNumber(1, input.getNumber(1) * gain)\n\
      output.setBool(1, not input.getBool(1))\n\
      output.setNumber(2, property.getBool('Armed') and 1 or 0)\n\
      if property.getText('Mode') == 'Knots' then output.setNumber(3, property.getNumber('Mode')) end\n\
      output.setNumber(4, #property.getText('Gain') + #property.getText('Armed'))\n\
    end";

fn lua(id: u32, from: u32, script: &str) -> String {
    part(56, id, &format!("script=\"{}\"", crate::classes::escape(script).replace('\n', "&#10;")), &[from], "")
}

#[test]
fn a_lua_block_reads_its_input_and_the_properties_and_writes_its_output() {
    let parts = [
        lua(10, 1, DOUBLER),
        part(34, 11, "n=\"Gain\"", &[], "<v text=\"2.0\" value=\"2\"/>"),
        part(33, 12, "n=\"Armed\" v=\"true\" on=\"yes\"", &[], ""),
        part(20, 13, "name=\"Mode\" i=\"1\"", &[], "<items><i l=\"Pass\"><v value=\"1\"/></i><i l=\"Knots\"><v value=\"1.94384\"/></i></items>"),
        // A second with the label of the first does not count.
        part(34, 14, "n=\"Gain\"", &[], "<v text=\"7\" value=\"7\"/>"),
    ];
    let mut b = bench(&["ci", "co=10"], &parts);
    assert_eq!((b.chip.scripts().len(), b.chip.scripts()[0].error()), (1, None));
    b.composites[0] = signal(0b10, &[(0, 21.0), (1, 5.0)]);
    assert!(b.tick());
    assert_eq!(b.c(0), signal(1, &[(0, 42.0), (1, 1.0), (2, 1.94384), (3, 6.0)]));
    assert!(!b.tick());
    b.composites[0] = signal(0b11, &[(0, -1.5)]);
    b.tick();
    assert_eq!(b.c(0), signal(0, &[(0, -3.0), (1, 1.0), (2, 1.94384), (3, 6.0)]));
}

#[test]
fn a_lua_block_that_fails_is_stopped_and_the_rest_goes_on() {
    let parts = [
        lua(10, 1, "n = 0\nfunction onTick()\n n = n + 1\n output.setNumber(1, n)\n if n == 3 then local x = nil + 1 end\nend"),
        // The screen is not a server's to draw on.
        lua(11, 1, "function onTick() output.setBool(2, true) screen.setColor(1, 2, 3) output.setBool(3, true) end"),
        lua(12, 1, "function onTick( output.setNumber(1, 1) end"),
        lua(13, 1, "x = input.getNumber(1) function onTick() output.setNumber(1, 1) end"),
        lua(14, 1, "function onTick() while true do end end"),
        lua(15, 1, ""),
        plain(55, 16, &[1]),
    ];
    let mut b = bench(&["ci", "co=10", "co=11", "co=12", "co=13", "co=14", "co=15", "fo=16"], &parts);
    let stopped = |b: &Bench| b.chip.scripts().iter().map(|s| s.stopped()).collect::<Vec<_>>();
    assert_eq!(stopped(&b), [0, 0, 3, 3, 0, 0]);
    let mut counted = Vec::new();
    for tick in 1..=5 {
        b.composites[0].bools = tick;
        b.tick();
        counted.push(b.c(0).numbers[0]);
        assert_eq!(b.f(0).to_bits(), tick);
    }
    // What it wrote before it failed stays.
    assert_eq!(counted, [1.0, 2.0, 3.0, 3.0, 3.0]);
    assert_eq!(stopped(&b), [2, 2, 3, 3, 2, 0]);
    assert!(b.chip.scripts()[0].error().is_some_and(|e| e.starts_with("5: ") && e.contains("arithmetic")), "{:?}", b.chip.scripts()[0].error());
    assert!(b.chip.scripts()[1].error().is_some_and(|e| e.contains("outside onDraw")));
    assert!(b.chip.scripts()[3].error().is_some_and(|e| e.contains("outside onTick")));
    assert!(b.chip.scripts()[4].error().is_some_and(|e| e.contains("max execution time exceeded (1000ms)")));
    assert_eq!((b.c(1).bools, b.c(2), b.c(3), b.c(5)), (0b10, Composite::default(), Composite::default(), Composite::default()));
    // Nothing moves any more but what comes in.
    assert!(!b.tick());
}

/// Its scripts loaded elsewhere and given back, a microprocessor is the
/// one [`Chip::new`] makes: the same scripts in the same places, stopped
/// alike, and it ticks alike.
#[test]
fn scripts_loaded_apart_make_the_same_chip() {
    let parts = [
        lua(10, 1, "n = 0\nfunction onTick()\n n = n + 1\n output.setNumber(1, n)\nend"),
        lua(11, 1, "function onTick( output.setNumber(1, 1) end"),
        plain(55, 12, &[1]),
        lua(13, 1, "t = {} for i = 1, 1000 do t[i] = i * 2 end function onTick() output.setNumber(2, t[7]) end"),
    ];
    let text = bench_text(&["ci", "co=10", "co=11", "co=13", "fo=12"], &parts);
    let plan = chips_in(&text).unwrap().remove(0);
    let whole = Chip::new(&plan);
    let (mut apart, later) = Chip::new_without_scripts(&plan);
    assert_eq!((apart.scripts().len(), later.len()), (0, 3));
    apart.give_scripts(later.iter().rev().map(|l| l.load(&Default::default(), &Default::default())).collect::<Vec<_>>().into_iter().rev().collect());
    assert_eq!(apart, whole);
    assert_eq!(format!("{apart:?}"), format!("{whole:?}"));
    let [bools, numbers, composites] = whole.slot_counts();
    let mut benches = [whole, apart].map(|chip| Bench { chip, bools: vec![false; bools], numbers: vec![0.0; numbers], composites: vec![Composite::default(); composites] });
    for _ in 0..3 {
        for b in &mut benches {
            b.tick();
        }
        assert_eq!((benches[0].c(0), benches[0].c(2)), (benches[1].c(0), benches[1].c(2)));
    }
    assert_eq!(benches[1].c(0).numbers[0], 3.0);
    assert_eq!(benches[1].c(2).numbers[1], 14.0);
}

#[test]
fn the_state_is_everything_inside_then_the_slots() {
    // The tractor's microprocessor: a pulse between its two connections.
    let mut b = bench(&["bi", "bo=10"], &[plain(48, 10, &[1])]);
    assert_eq!(b.chip.state_len(), 25);
    let mut state = [0xEE; 25];
    b.chip.write_state(&mut state, &b.bools, &b.numbers, &b.composites);
    let blank = [[0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0].as_slice(), &[0xEE, 0xEE, 0xEE, 0xEE, 0, 0xEE, 0xEE, 0xEE, 0xEE, 0, 0, 0, 0, 0]].concat();
    assert_eq!(state, blank[..]);
    b.bools[0] = true;
    b.tick();
    b.chip.write_state(&mut state, &b.bools, &b.numbers, &b.composites);
    // The pulse's input, output and what it saw last; each connection's
    // two sides; the damage; the two slots, with what says whether they
    // are connected left alone; the flicker's count.
    let pulsed = [[1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0].as_slice(), &[0xEE, 0xEE, 0xEE, 0xEE, 1, 0xEE, 0xEE, 0xEE, 0xEE, 1, 0, 0, 0, 0]].concat();
    assert_eq!(state, pulsed[..]);
    // A stretch of another length is left alone.
    let mut short = [7; 24];
    b.chip.write_state(&mut short, &b.bools, &b.numbers, &b.composites);
    assert_eq!(short, [7; 24]);

    // Numbers, counts and composites: a blinker, a function of one
    // input, a writer of one channel.
    let parts = [part(27, 10, "", &[1], ""), part(45, 11, "e=\"x+0.5\"", &[2], ""), part(32, 12, "i=\"1\"", &[3, 11], "")];
    let mut b = bench(&["bi", "fi", "ci", "co=12", "fo=11"], &parts);
    b.chip.place([3, 2, 1]);
    let (mut bools, mut numbers, mut composites) = (vec![false; 4], vec![0.0; 4], vec![Composite::default(); 3]);
    (bools[3], numbers[2], composites[1]) = (true, 4.0, signal(1 << 7, &[(31, -1.0)]));
    for _ in 0..2 {
        b.chip.tick(&mut bools, &mut numbers, &mut composites);
    }
    // The slots are where they were said to be.
    assert_eq!((numbers[3], composites[2]), (4.5, signal(1 << 7, &[(1, 4.5), (31, -1.0)])));
    let inside = (1 + 1 + 4) + (4 + 4) + (132 + 4 + 132) + (1 + 1) + (4 + 4) + 2 * (132 + 132) + (4 + 4);
    assert_eq!(b.chip.state_len(), inside + 4 + 5 + 2 * 8 + 2 * 136 + 4);
    let mut state = vec![0u8; b.chip.state_len()];
    b.chip.write_state(&mut state, &bools, &numbers, &composites);
    let number = |at: usize| f32::from_le_bytes(state[at..at + 4].try_into().unwrap());
    // The blinker: on, on, two ticks counted.
    assert_eq!(state[..6], [1, 1, 2, 0, 0, 0]);
    assert_eq!((number(6), number(10)), (4.0, 4.5));
    // The writer's input, the number it writes, its output: channel 2.
    let writer = 14;
    assert_eq!((state[writer], number(writer + 4 + 4 * 31), number(writer + 132)), (1 << 7, -1.0, 4.5));
    assert_eq!((state[writer + 136], number(writer + 136 + 4 + 4), number(writer + 136 + 4 + 4 * 31)), (1 << 7, 4.5, -1.0));
    // The slots: on/off in, numbers in and out, composites in and out.
    let slots = inside + 4;
    assert_eq!(state[slots + 4], 1);
    assert_eq!((number(slots + 5 + 4), number(slots + 13 + 4)), (4.0, 4.5));
    assert_eq!((state[slots + 21 + 4], state[slots + 21 + 136 + 4], number(slots + 21 + 136 + 4 + 4 + 4)), (1 << 7, 1 << 7, 4.5));
}

#[test]
fn a_damaged_microprocessor_gives_nothing_and_stands_still() {
    let mut b = bench(&["bi", "bo=10", "fo=11"], &[plain(28, 10, &[1]), part(37, 11, "", &[1, 0, 0], "")]);
    b.bools[0] = true;
    b.tick();
    b.tick();
    assert_eq!((b.b(0), b.f(0)), (true, 2.0));
    // Dark: its outputs are nothing, and nothing inside counts on.
    b.chip.damage = 2;
    assert!(b.tick());
    assert_eq!((b.b(0), b.f(0)), (false, 0.0));
    assert!(!b.tick());
    b.chip.damage = 0;
    b.tick();
    assert_eq!((b.b(0), b.f(0)), (true, 3.0));
    // Flickering: five ticks of work, six dark.
    b.chip.damage = 1;
    let seen: Vec<f32> = (0..13).map(|_| {
        b.tick();
        b.f(0)
    }).collect();
    assert_eq!(seen, [4.0, 5.0, 6.0, 7.0, 8.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 9.0, 10.0]);
}

#[test]
fn groups_inside_the_group_run_but_are_wired_to_nothing() {
    let text = "<microprocessor_definition width=\"1\" length=\"1\"><nodes><n id=\"1\" component_id=\"1\"><node/></n></nodes><group>\
        <components><c type=\"16\"><object id=\"10\"/></c></components>\
        <components_bridge><c type=\"1\"><object id=\"1\"><in1 component_id=\"20\"/></object></c></components_bridge>\
        <groups><g><components><c type=\"16\"><object id=\"20\"/></c><c><object id=\"21\"><in1 component_id=\"20\"/></object></c>\
        <c type=\"56\"><object id=\"22\" script=\"function onTick() output.setNumber(1, property.getNumber('deep')) end\"/></c>\
        <c type=\"34\"><object id=\"23\" n=\"deep\"><v value=\"3\"/></object></c></components>\
        <components_bridge><c><object id=\"24\"/></c></components_bridge></g></groups></group></microprocessor_definition>";
    let mut b = Bench::of(text);
    // Five parts work, and a script is loaded that finds a property of
    // its own group.
    assert_eq!((b.chip.parts.len(), b.chip.scripts().len()), (5, 1));
    b.tick();
    // The connection names a part of the inner group, which is not
    // looked for there; inside, "on" is on, the "not" wired to it sees
    // nothing of it, and the script has run.
    assert!(!b.b(0));
    let inner = &b.chip.parts[1..];
    assert_eq!((b.chip.bools[inner[0].b as usize], b.chip.bools[inner[1].b as usize..][..2].to_vec()), (true, vec![false, true]));
    assert_eq!(b.chip.composites[inner[2].c as usize + 1].numbers[0], 3.0);
    // Their state follows the group's own: the constant, the connection;
    // then the inner constant, the not, the script's two composites, the
    // number, the inner connection.
    assert_eq!(b.chip.state_len(), (1 + 2) + (1 + 2 + 264 + 4 + 2) + 4 + 5 + 4);
}

/// Every `.xml` under a folder, however deep.
fn documents(folder: &std::path::Path, found: &mut Vec<std::path::PathBuf>) {
    for entry in std::fs::read_dir(folder).into_iter().flatten().flatten() {
        let path = entry.path();
        if path.is_dir() {
            documents(&path, found);
        } else if path.extension().is_some_and(|e| e.eq_ignore_ascii_case("xml")) {
            found.push(path);
        }
    }
}

/// The game's own microprocessors, with `SW_GAME_ROM` the game's `rom`
/// folder: every one in every document under `data` - the vehicles that
/// come with the game, those of its missions and of its world - is read,
/// built and run, with nothing coming in and with something. Without the
/// variable nothing is checked.
#[test]
fn the_games_microprocessors_are_built_and_run() {
    let Ok(rom) = std::env::var("SW_GAME_ROM") else {
        eprintln!("SW_GAME_ROM is not set: nothing checked");
        return;
    };
    let data = std::path::Path::new(&rom).join("data");
    let mut files = Vec::new();
    documents(&data, &mut files);
    files.sort();
    assert!(data.join("preset_vehicles_advanced").is_dir(), "{} has no preset vehicles", data.display());
    let (mut with, mut chips, mut parts, mut bridges, mut nodes, mut slots, mut values) = (0, 0, 0, 0, 0, 0, 0);
    let (mut functions, mut compiled, mut scripts) = (0, 0, 0);
    let mut kinds = [0usize; 60];
    let mut stopped: std::collections::BTreeMap<String, usize> = Default::default();
    let mut folders: std::collections::BTreeMap<String, usize> = Default::default();
    for file in &files {
        let text = String::from_utf8_lossy(&std::fs::read(file).unwrap()).into_owned();
        if !text.contains("<microprocessor_definition") {
            continue;
        }
        let plans = chips_in(&text).unwrap_or_else(|e| panic!("{}: {e}", file.display()));
        with += 1;
        let folder = file.parent().and_then(|p| p.strip_prefix(&data).ok()).and_then(|p| p.components().next());
        *folders.entry(folder.map_or_else(String::new, |f| f.as_os_str().to_string_lossy().into_owned())).or_default() += plans.len();
        for plan in &plans {
            chips += 1;
            assert_eq!(plan.doubt, None, "{}", file.display());
            let state = plan.state().unwrap_or_else(|e| panic!("{}: {e}", file.display()));
            let inside: usize = state.iter().map(|field| match field.value {
                Value::Bool => 1,
                Value::Composite => 132,
                _ => 4,
            }).sum();
            let all = plan.root.parts();
            parts += all.iter().filter(|p| !p.is_bridge).count();
            bridges += all.iter().filter(|p| p.is_bridge).count();
            nodes += plan.nodes.len();
            all.iter().filter(|p| !p.is_bridge).for_each(|p| kinds[p.kind as usize] += 1);
            let mut chip = Chip::new(plan);
            slots += chip.slots().len();
            values += chip.size().1;
            let [b, f, c] = chip.slot_counts();
            assert_eq!(chip.state_len(), inside + 4 + 5 * b + 8 * f + 136 * c + 4, "{}", file.display());
            for part in &chip.parts {
                if let Block::Function3 { len, .. } | Block::Function8 { len, .. } | Block::Function1 { len, .. } | Block::FunctionBool { len, .. } = part.block {
                    functions += 1;
                    compiled += usize::from(len > 0);
                }
            }
            // Two seconds with nothing coming in, two with something.
            let (mut bools, mut numbers, mut composites) = (vec![false; b], vec![0.0f32; f], vec![Composite::default(); c]);
            for _ in 0..120 {
                chip.tick(&mut bools, &mut numbers, &mut composites);
            }
            let (takes_b, takes_f, takes_c) = (chip.wires[0].slots.1 as usize, chip.wires[1].slots.1 as usize, chip.wires[2].slots.1 as usize);
            for tick in 0..120 {
                bools[..takes_b].iter_mut().enumerate().for_each(|(n, value)| *value = (tick / 7 + n) % 3 != 0);
                numbers[..takes_f].iter_mut().enumerate().for_each(|(n, value)| *value = (n as f32 - 1.5) * (1.0 + tick as f32 / 16.0));
                for (n, value) in composites[..takes_c].iter_mut().enumerate() {
                    value.bools = 0xA5A5_0F0Fu32.rotate_left(tick as u32 + n as u32);
                    value.numbers = std::array::from_fn(|channel| (channel as f32 - 8.0) * 0.25 + tick as f32 / 32.0);
                }
                chip.tick(&mut bools, &mut numbers, &mut composites);
            }
            let mut block = vec![0u8; chip.state_len()];
            chip.write_state(&mut block, &bools, &numbers, &composites);
            for script in chip.scripts() {
                scripts += 1;
                if let Some(why) = script.error() {
                    let why = why.trim_start_matches(|c: char| c.is_ascii_digit() || c == ':' || c == ' ');
                    *stopped.entry(format!("{} {}", script.stopped(), why.chars().take(48).collect::<String>())).or_default() += 1;
                }
            }
        }
    }
    assert!(chips > 0, "no microprocessor in {} documents under {}", files.len(), data.display());
    let used = kinds.iter().filter(|count| **count > 0).count();
    println!(
        "vehicle chips: {chips} microprocessors in {with} of {} documents built and run 240 ticks each: {parts} parts of {used} kinds, \
         {bridges} connections, {nodes} nodes with {slots} slots, {values} values; {compiled} of {functions} expressions compile; \
         {scripts} scripts, {} stopped",
        files.len(),
        stopped.values().sum::<usize>()
    );
    println!("vehicle chips by folder: {folders:?}");
    for (why, count) in &stopped {
        println!("vehicle chips: {count} script(s) stopped: {why}");
    }
    let missing: Vec<usize> = (0..60).filter(|kind| kinds[*kind] == 0).collect();
    println!("vehicle chips: kinds of part not in the game's documents: {missing:?}");
}

#[test]
fn rework_lets_the_parts_work_once_on_values_from_a_state_block() {
    let b = bench(&["fi", "fi", "fo=10"], &[plain(6, 10, &[1, 2])]);
    let mut state = vec![0u8; b.chip.state_len()];
    b.chip.write_state(&mut state, &b.bools, &b.numbers, &b.composites);
    // The adder's in1, in2, out1 come first.
    state[0..4].copy_from_slice(&1.5f32.to_le_bytes());
    state[4..8].copy_from_slice(&2.25f32.to_le_bytes());
    let again = b.chip.rework(&state).unwrap();
    assert_eq!(f32::from_le_bytes(again[8..12].try_into().unwrap()), 3.75);
    assert_eq!(&again[..8], &state[..8]);
    assert_eq!(&again[12..], &state[12..]);
    // The labels cover the whole stretch, the adder's numbers first.
    let labels = b.chip.state_labels();
    assert_eq!(labels.iter().map(|(_, len)| len).sum::<usize>(), state.len());
    assert!(labels[0].0.starts_with("part0 Add"), "{labels:?}");
    assert!(b.chip.rework(&state[1..]).is_none());
}

/// With `--lua-guard` a vehicle's scripts get their time and no more: the
/// ones over it wait, all of them get their turn, and one that costs
/// little is never put off.
#[test]
fn scripts_over_a_vehicles_time_take_turns() {
    use std::time::Duration;
    let mut purse = Purse::default();
    let mut runs = [0u32; 10];
    let mut spent = Duration::ZERO;
    for _ in 0..1000 {
        purse.begin(true);
        for run in &mut runs {
            if purse.lets() {
                *run += 1;
                spent += Duration::from_millis(5);
                purse.took(Duration::from_millis(5));
            }
        }
    }
    // Ten of 5 ms want 50 ms a tick and get 8 on average.
    assert!((7_900..=8_100).contains(&spent.as_millis()), "{spent:?}");
    assert!(runs.iter().max().unwrap() - runs.iter().min().unwrap() <= 1, "{runs:?}");

    let mut purse = Purse::default();
    for _ in 0..1000 {
        purse.begin(true);
        assert!((0..70).all(|_| {
            let lets = purse.lets();
            purse.took(Duration::from_micros(100));
            lets
        }));
        assert!(!purse.is_behind());
    }
}

/// Without the guard the scripts of mods' parts still have a limit, a wider
/// one: half a second at once, then a tick's time each tick.
#[test]
fn mods_scripts_have_a_limit_without_the_guard() {
    use std::time::Duration;
    let mut purse = Purse::default();
    let mut runs = Vec::new();
    for _ in 0..100 {
        purse.begin(false);
        let ran = (0..1000).filter(|_| {
            let lets = purse.lets();
            if lets {
                purse.took(Duration::from_millis(1));
            }
            lets
        });
        runs.push(ran.count());
    }
    assert_eq!(runs[0], 500);
    assert!((1500..=1600).contains(&runs[1..].iter().sum::<usize>()), "{runs:?}");
}

/// A purse that microprocessors side by side take parts of is, put together
/// again, the one that they would have taken from one after the other; and
/// near its end they do take it one after the other.
#[test]
fn a_purse_taken_in_parts_is_the_same_purse() {
    use std::time::Duration;
    let cost = |tick: u64, script: u64| Duration::from_micros(200 + tick * 2 + 50 * (script % 3));
    let (mut whole, mut parted, mut parts, mut alone) = (Purse::default(), Purse::default(), 0, 0);
    for tick in 0..800 {
        whole.begin(true);
        parted.begin(true);
        let run = |purse: &mut Purse, script: u64| {
            if purse.lets() {
                purse.took(cost(tick, script));
            }
        };
        (0..12).for_each(|script| run(&mut whole, script));
        if parted.has_room() {
            let mut own = parted.parts(3);
            for (chip, own) in (0..).zip(&mut own) {
                (0..4).for_each(|k| run(own, chip * 4 + k));
            }
            own.iter().for_each(|own| parted.take_back(own));
            parts += 1;
        } else {
            (0..12).for_each(|script| run(&mut parted, script));
            alone += 1;
        }
        assert_eq!(parted, whole, "tick {tick}");
    }
    assert!(parts > 100 && alone > 100, "{parts} {alone}");
    // What one part puts off is counted among all scripts.
    let mut purse = Purse::default();
    purse.begin(true);
    let mut own = purse.parts(2);
    (0..4).for_each(|_| assert!(own[0].lets()));
    for _ in 0..3 {
        if own[1].lets() {
            own[1].took(Duration::from_millis(13));
        }
    }
    own.iter().for_each(|own| purse.take_back(own));
    assert!(purse.is_behind() && purse.put_off == Some(6));
}

/// Scripts that cost little in the last tick and much in this one get no
/// more time side by side than one after the other, but for those that were
/// begun at once on other threads; the first put off is the next to run.
#[test]
fn microprocessors_side_by_side_share_one_vehicles_time() {
    use std::time::Duration;
    let mut purse = Purse::default();
    let run = |own: &mut Purse, time: Duration| {
        let lets = own.lets();
        if lets {
            own.took(time);
        }
        lets
    };
    for _ in 0..3 {
        purse.begin(true);
        (0..200).for_each(|_| assert!(run(&mut purse, Duration::from_micros(10))));
    }
    purse.begin(true);
    assert!(purse.has_room());
    let mut own = purse.parts(200);
    // Four threads begin one each before any is done.
    assert!(own[..4].iter_mut().all(Purse::lets));
    own[..4].iter_mut().for_each(|own| own.took(Duration::from_millis(10)));
    assert_eq!(own[4..].iter_mut().map(|own| run(own, Duration::from_millis(10))).filter(|ran| *ran).count(), 0);
    own.iter().for_each(|own| purse.take_back(own));
    assert!(purse.is_behind() && purse.put_off == Some(4) && purse.seen == 200 && purse.owed >= 40_000);
    let next = (0..).find(|_| {
        purse.begin(true);
        assert!(!purse.has_room());
        (0..200).map(|k| (k, purse.lets())).find(|(_, lets)| *lets).is_some_and(|(k, _)| k == 4)
    });
    assert!(next.is_some_and(|ticks| ticks < 5), "{next:?}");
}
