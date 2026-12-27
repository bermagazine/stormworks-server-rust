//! The expressions of the function blocks: `clamp(x+y/100,-1,1)`,
//! `(x&!y)|(!x&y)`.
//!
//! The original (`reference/notes/microprocessor_logic.md`, Part C) turns
//! the text into a list of steps once - numbers and inputs are put on a
//! stack, every operator takes its arguments off it and puts its result
//! back - and runs that list each tick, in single precision. So does
//! this: [`numeric`] and [`boolean`] add the steps of a text to a
//! program, [`number`] and [`truth`] run them.
//!
//! The language is what the original's reading of it makes it, quirks
//! included: every character but digits, lower-case letters and
//! `+-*/^%,.()&|!` is thrown away before anything is read (so `SIN(X)` is
//! `()`), a sign binds tighter than `^` (`-x^2` is `(-x)^2`), `round`
//! takes two arguments, a function's name without brackets takes what
//! follows it, and what does not come down to exactly one value is no
//! expression at all: the block then leaves its output alone.

/// One step of a program.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Op {
    /// One of the block's inputs: `x y z w a b c d` are 0 to 7.
    Input(u8),
    Number(f32),
    Multiply,
    Divide,
    Power,
    Modulo,
    Add,
    Subtract,
    Negate,
    /// A `+` in front of a value.
    Keep,
    Sin,
    Cos,
    Tan,
    Asin,
    Acos,
    Atan,
    Atan2,
    Max,
    Min,
    Ceil,
    Floor,
    Round,
    Abs,
    Sgn,
    Sqrt,
    Len,
    Len2,
    Lerp,
    Clamp,
    /// For the on/off blocks: `true`, `false`, `&`, `|`, `^`, `!`.
    Bool(bool),
    And,
    Or,
    Xor,
    Not,
}

impl Op {
    /// How many values it takes off the stack.
    fn arity(self) -> usize {
        match self {
            Op::Input(_) | Op::Number(_) | Op::Bool(_) => 0,
            Op::Negate | Op::Keep | Op::Sin | Op::Cos | Op::Tan | Op::Asin | Op::Acos | Op::Atan => 1,
            Op::Ceil | Op::Floor | Op::Abs | Op::Sgn | Op::Sqrt | Op::Not => 1,
            Op::Lerp | Op::Clamp => 3,
            _ => 2,
        }
    }
}

/// The stack holds this many values and no more.
const STACK: usize = 32;
/// Below this a divisor counts as 0, and the result is 0.
const EPSILON: f32 = f32::EPSILON;
/// The characters that are kept of a text.
const KEPT: &[u8] = b"0123456789+-*/^%,.abcdefghijklmnopqrstuvwxyz()&|!";
const NAMES: [&str; 8] = ["x", "y", "z", "w", "a", "b", "c", "d"];

/// What a run of characters is.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Token {
    Operand(Op),
    Open,
    Close,
    Comma,
    /// A sign or a `!` in front of a value.
    Prefix(Op),
    /// Between two values: how tightly it binds, and whether a row of
    /// them is taken from the right (`x^y^z`).
    Infix(Op, u8, bool),
    Function(Op),
    Invalid,
}

/// Adds the steps of a number expression to `program`. Returns where they
/// begin and how many there are; `None` when the text is no expression,
/// and then nothing is added.
pub fn numeric(text: &str, program: &mut Vec<Op>) -> Option<(u32, u32)> {
    compile(text, true, program)
}

/// The same for an on/off expression.
pub fn boolean(text: &str, program: &mut Vec<Op>) -> Option<(u32, u32)> {
    compile(text, false, program)
}

/// Runs the steps of a number expression. They have to be what
/// [`numeric`] made.
pub fn number(program: &[Op], inputs: &[f32; 8]) -> f32 {
    let mut stack = [0.0f32; STACK];
    let mut top = 0;
    for op in program {
        let arity = match *op {
            Op::Input(n) => {
                stack[top] = inputs[usize::from(n & 7)];
                top += 1;
                continue;
            }
            Op::Number(value) => {
                stack[top] = value;
                top += 1;
                continue;
            }
            op => op.arity(),
        };
        // The argument given first lies deepest.
        let (a, b, c) = match arity {
            1 => (stack[top - 1], 0.0, 0.0),
            2 => (stack[top - 2], stack[top - 1], 0.0),
            _ => (stack[top - 3], stack[top - 2], stack[top - 1]),
        };
        top -= arity - 1;
        stack[top - 1] = match *op {
            Op::Multiply => a * b,
            Op::Add => a + b,
            Op::Subtract => a - b,
            Op::Divide if EPSILON > b.abs() => 0.0,
            Op::Divide => a / b,
            Op::Modulo if EPSILON > b.abs() => 0.0,
            Op::Modulo => a % b,
            // Nothing or less to a power below 1 is 0.
            Op::Power if a < EPSILON && b < 1.0 => 0.0,
            Op::Power => a.powf(b),
            Op::Negate => -a,
            Op::Sin => a.sin(),
            Op::Cos => a.cos(),
            Op::Tan => a.tan(),
            Op::Asin if a.abs() <= 1.0 => a.asin(),
            Op::Acos if a.abs() <= 1.0 => a.acos(),
            Op::Asin | Op::Acos => 0.0,
            Op::Atan => a.atan(),
            Op::Atan2 => a.atan2(b),
            Op::Max if a > b => a,
            Op::Min if a < b => a,
            Op::Max | Op::Min => b,
            Op::Ceil => a.ceil(),
            Op::Floor => a.floor(),
            // `a` to the nearest multiple of `b`.
            Op::Round if EPSILON > b.abs() => 0.0,
            Op::Round => ((1.0 / b) * a + 0.5).floor() * b,
            Op::Abs => a.abs(),
            Op::Sgn if a >= 0.0 => 1.0,
            Op::Sgn => -1.0,
            Op::Sqrt if a > 0.0 => a.sqrt(),
            Op::Sqrt => 0.0,
            Op::Len => (a * a + b * b).sqrt(),
            Op::Len2 => a * a + b * b,
            Op::Lerp => (b - a) * c + a,
            Op::Clamp => {
                let raised = if a > b { a } else { b };
                if raised < c {
                    raised
                } else {
                    c
                }
            }
            _ => a,
        };
    }
    stack[0]
}

/// Runs the steps of an on/off expression. They have to be what
/// [`boolean`] made.
pub fn truth(program: &[Op], inputs: &[bool; 8]) -> bool {
    let mut stack = [false; STACK];
    let mut top = 0;
    for op in program {
        match *op {
            Op::Input(n) => {
                stack[top] = inputs[usize::from(n & 7)];
                top += 1;
            }
            Op::Bool(value) => {
                stack[top] = value;
                top += 1;
            }
            Op::Not => stack[top - 1] = !stack[top - 1],
            op => {
                let (a, b) = (stack[top - 2], stack[top - 1]);
                top -= 1;
                stack[top - 1] = match op {
                    Op::And => a && b,
                    Op::Or => a || b,
                    _ => a != b,
                };
            }
        }
    }
    stack[0]
}

fn compile(text: &str, is_numeric: bool, program: &mut Vec<Op>) -> Option<(u32, u32)> {
    let kept: Vec<u8> = text.bytes().filter(|b| KEPT.contains(b)).collect();
    let tokens = tokens(&kept, is_numeric);
    let first = program.len();
    if !ordered(&tokens, program) || !comes_to_one_value(&program[first..]) {
        program.truncate(first);
        return None;
    }
    Some((u32::try_from(first).ok()?, u32::try_from(program.len() - first).ok()?))
}

/// The kind of a character: 0 a letter, 1 of a number, 2 a bracket, 3 an
/// operator, 4 a comma, 6 anything else.
fn class(character: u8, is_numeric: bool) -> u8 {
    match character {
        b'a'..=b'z' => 0,
        b'0'..=b'9' | b'.' => 1,
        b'(' | b')' => 2,
        b',' => 4,
        b'!' | b'^' => 3,
        b'%' | b'*' | b'+' | b'-' | b'/' if is_numeric => 3,
        b'&' | b'|' if !is_numeric => 3,
        _ => 6,
    }
}

/// Cuts the text into runs of characters of one kind - brackets and
/// operators one by one - and says what each is.
fn tokens(kept: &[u8], is_numeric: bool) -> Vec<Token> {
    let mut tokens: Vec<Token> = Vec::new();
    let mut start = 0;
    for at in 1..=kept.len() {
        if at < kept.len() {
            let (now, before) = (class(kept[at], is_numeric), class(kept[at - 1], is_numeric));
            if now == before && before != 2 && before != 3 {
                continue;
            }
            // Three names end in a digit, which is taken into the name.
            let name = &kept[start..=at];
            if is_numeric && now == 1 && class(kept[start], true) == 0 && matches!(name, b"atan2" | b"pi2" | b"len2") {
                continue;
            }
        }
        let token = match is_numeric {
            true => numeric_token(&kept[start..at], tokens.last()),
            false => boolean_token(&kept[start..at]),
        };
        tokens.push(token);
        start = at;
    }
    // A text of nothing is one run of nothing, which is nothing known.
    if kept.is_empty() {
        tokens.push(Token::Invalid);
    }
    tokens
}

fn numeric_token(run: &[u8], before: Option<&Token>) -> Token {
    let binary = |op, binds| Token::Infix(op, binds, false);
    match run {
        [b'a'..=b'z', ..] => {
            let name = std::str::from_utf8(run).unwrap_or("");
            if let Some(input) = NAMES.iter().position(|n| *n == name) {
                return Token::Operand(Op::Input(input as u8));
            }
            match name {
                "pi" => Token::Operand(Op::Number(f32::from_bits(0x4049_0FDB))),
                "pi2" => Token::Operand(Op::Number(f32::from_bits(0x40C9_0FDB))),
                "sin" => Token::Function(Op::Sin),
                "cos" => Token::Function(Op::Cos),
                "tan" => Token::Function(Op::Tan),
                "asin" => Token::Function(Op::Asin),
                "acos" => Token::Function(Op::Acos),
                "atan" => Token::Function(Op::Atan),
                "atan2" => Token::Function(Op::Atan2),
                "max" => Token::Function(Op::Max),
                "min" => Token::Function(Op::Min),
                "ceil" => Token::Function(Op::Ceil),
                "floor" => Token::Function(Op::Floor),
                "round" => Token::Function(Op::Round),
                "abs" => Token::Function(Op::Abs),
                "sgn" => Token::Function(Op::Sgn),
                "sqrt" => Token::Function(Op::Sqrt),
                "len" => Token::Function(Op::Len),
                "len2" => Token::Function(Op::Len2),
                "lerp" => Token::Function(Op::Lerp),
                "clamp" => Token::Function(Op::Clamp),
                _ => Token::Invalid,
            }
        }
        // Digits with at most one point among them; a point alone is 0.
        [b'0'..=b'9' | b'.', ..] => {
            if run.iter().filter(|b| **b == b'.').count() > 1 {
                return Token::Invalid;
            }
            let value: f64 = std::str::from_utf8(run).ok().and_then(|t| t.parse().ok()).unwrap_or(0.0);
            Token::Operand(Op::Number(value as f32))
        }
        b"(" => Token::Open,
        b")" => Token::Close,
        b"*" => binary(Op::Multiply, 3),
        b"/" => binary(Op::Divide, 3),
        b"%" => binary(Op::Modulo, 3),
        b"^" => Token::Infix(Op::Power, 4, true),
        // Between two values when a value or a closing bracket comes
        // before; else a sign.
        b"+" | b"-" => match (before, run[0]) {
            (Some(Token::Operand(_) | Token::Close), b'+') => binary(Op::Add, 2),
            (Some(Token::Operand(_) | Token::Close), _) => binary(Op::Subtract, 2),
            (_, b'+') => Token::Prefix(Op::Keep),
            _ => Token::Prefix(Op::Negate),
        },
        b"," => Token::Comma,
        _ => Token::Invalid,
    }
}

fn boolean_token(run: &[u8]) -> Token {
    match run {
        b"true" => Token::Operand(Op::Bool(true)),
        b"false" => Token::Operand(Op::Bool(false)),
        [name @ b'a'..=b'z'] => match NAMES.iter().position(|n| n.as_bytes()[0] == *name) {
            Some(input) => Token::Operand(Op::Input(input as u8)),
            None => Token::Invalid,
        },
        b"(" => Token::Open,
        b")" => Token::Close,
        b"&" => Token::Infix(Op::And, 3, false),
        b"|" => Token::Infix(Op::Or, 2, false),
        b"^" => Token::Infix(Op::Xor, 4, false),
        b"!" => Token::Prefix(Op::Not),
        b"," => Token::Comma,
        _ => Token::Invalid,
    }
}

/// Puts the steps in the order they are run in (the "shunting yard"),
/// adding them to `program`. `false` when the text cannot be an
/// expression.
fn ordered(tokens: &[Token], program: &mut Vec<Op>) -> bool {
    // What waits for its arguments: brackets, signs, operators, names.
    let mut waiting: Vec<Token> = Vec::new();
    let binds = |token: &Token| match token {
        Token::Prefix(_) => 5,
        Token::Infix(_, binds, _) => *binds,
        _ => 1,
    };
    let step = |token: Token| match token {
        Token::Prefix(op) | Token::Infix(op, _, _) | Token::Function(op) => Some(op),
        _ => None,
    };
    for token in tokens {
        match *token {
            Token::Invalid => return false,
            Token::Operand(op) => program.push(op),
            Token::Prefix(_) | Token::Function(_) | Token::Open => waiting.push(*token),
            // Up to the bracket the arguments are in; the bracket stays.
            Token::Comma => {
                while waiting.last().is_some_and(|top| *top != Token::Open) {
                    program.extend(waiting.pop().and_then(step));
                }
            }
            Token::Infix(_, mine, from_the_right) => {
                while waiting.last().is_some_and(|top| if from_the_right { binds(top) > mine } else { binds(top) >= mine }) {
                    program.extend(waiting.pop().and_then(step));
                }
                waiting.push(*token);
            }
            Token::Close => {
                loop {
                    match waiting.pop() {
                        None => return false,
                        Some(Token::Open) => break,
                        Some(top) => program.extend(step(top)),
                    }
                }
                // A name in front of the bracket takes what was in it.
                if matches!(waiting.last(), Some(Token::Function(_))) {
                    program.extend(waiting.pop().and_then(step));
                }
            }
        }
    }
    // A bracket left open is found here when it is the last to wait, and
    // by the original's trial run when it is not: no expression either
    // way.
    while let Some(top) = waiting.pop() {
        match step(top) {
            Some(op) => program.push(op),
            None => return false,
        }
    }
    true
}

/// The original's trial run: every step finds its arguments, the stack is
/// never too high, and exactly one value is left. Nothing of this depends
/// on the inputs, so steps that pass can be run without looking again.
fn comes_to_one_value(program: &[Op]) -> bool {
    let mut height = 0usize;
    for op in program {
        match op.arity() {
            0 if height >= STACK => return false,
            0 => height += 1,
            arity if height < arity => return false,
            arity => height -= arity - 1,
        }
    }
    height == 1
}

#[cfg(test)]
mod tests {
    use super::*;

    /// What a number expression comes to with `x y z w a b c d`, or
    /// `None` when it is none.
    fn value(text: &str, inputs: [f32; 8]) -> Option<f32> {
        let mut program = vec![Op::Keep];
        let found = numeric(text, &mut program);
        match found {
            Some((first, len)) => {
                assert_eq!((first, first + len), (1, program.len() as u32), "{text}");
                Some(number(&program[1..], &inputs))
            }
            None => {
                assert_eq!(program, [Op::Keep], "{text}");
                None
            }
        }
    }

    fn xyz(text: &str, x: f32, y: f32, z: f32) -> Option<f32> {
        value(text, [x, y, z, 0.0, 0.0, 0.0, 0.0, 0.0])
    }

    fn on_off(text: &str, inputs: [bool; 8]) -> Option<bool> {
        let mut program = Vec::new();
        let (first, len) = boolean(text, &mut program)?;
        Some(truth(&program[first as usize..][..len as usize], &inputs))
    }

    #[test]
    fn the_expressions_of_the_games_own_vehicles_come_to_what_they_say() {
        assert_eq!(xyz("lerp(y,z,x)*1.06", 0.5, 2.0, 4.0), Some((4.0f32 - 2.0) * 0.5 + 2.0).map(|v| v * 1.06));
        assert_eq!(xyz("y*sgn(x)*sqrt(abs(x))", -4.0, 3.0, 0.0), Some(-6.0));
        assert_eq!(xyz("clamp(x+y/100,-1,1)", 0.5, 25.0, 0.0), Some(0.75));
        assert_eq!(xyz("clamp(x+y/100,-1,1)", -3.0, 25.0, 0.0), Some(-1.0));
        assert_eq!(xyz("x+y/25-x/25", 50.0, 25.0, 0.0), Some(49.0));
        assert_eq!(xyz("x+y*z", 1.0, 2.0, 3.0), Some(7.0));
        assert_eq!(xyz("max(x,y)", 1.0, 2.0, 0.0), Some(2.0));
        assert_eq!(xyz("((x*((y+0.05)*0.3)-0.8)+((1-z)*0.7)*x)", 2.0, 0.95, 0.5), Some((2.0f32 * ((0.95f32 + 0.05) * 0.3) - 0.8) + ((1.0f32 - 0.5) * 0.7) * 2.0));
        let eight = [0.5, 3.0, 4.0, 10.0, 0.0, 0.0, 0.0, 0.0];
        assert_eq!(value("w*lerp(1,x,clamp(y/z,0,1))", eight), Some(10.0 * ((0.5 - 1.0) * 0.75 + 1.0)));
        // A divisor of nothing gives nothing, not infinity.
        assert_eq!(value("w*lerp(1,x,clamp(y/z,0,1))", [0.5, 3.0, 0.0, 10.0, 0.0, 0.0, 0.0, 0.0]), Some(10.0));
        assert_eq!(xyz("-x", 2.5, 0.0, 0.0), Some(-2.5));
        assert_eq!(xyz("x/-2", 5.0, 0.0, 0.0), Some(-2.5));
        assert_eq!(xyz("(2^x)-1", 3.0, 0.0, 0.0), Some(7.0));
        // The blank is thrown away; to the nearest whole number.
        assert_eq!(xyz("round (x, 1)", 2.5, 0.0, 0.0), Some(3.0));
        assert_eq!(xyz("round (x, 1)", -2.6, 0.0, 0.0), Some(-3.0));
        assert_eq!(xyz("0.2", 9.0, 0.0, 0.0), Some(0.2));
        assert_eq!(xyz("x*1.943844", 2.0, 0.0, 0.0), Some(2.0 * 1.943844));
        assert_eq!(xyz("(x/187.50)*100", 375.0, 0.0, 0.0), Some(200.0));
        assert_eq!(xyz("x*60*60", 2.0, 0.0, 0.0), Some(7200.0));
        let all = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0];
        assert_eq!(value("x+y*z-w/a+b*c-d", all), Some(1.0 + 6.0 - 0.8 + 42.0 - 8.0));
    }

    #[test]
    fn signs_powers_and_names_bind_as_the_original_binds_them() {
        // A sign binds tighter than a power to what is left of the power.
        assert_eq!(xyz("-x^2", 3.0, 0.0, 0.0), Some(9.0));
        assert_eq!(xyz("2^-x", 1.0, 0.0, 0.0), Some(0.5));
        assert_eq!(xyz("x^y^z", 2.0, 3.0, 2.0), Some(512.0));
        assert_eq!(xyz("-x*y", 2.0, 3.0, 0.0), Some(-6.0));
        assert_eq!(xyz("x-y-z", 10.0, 3.0, 2.0), Some(5.0));
        assert_eq!(xyz("x/y*z", 12.0, 3.0, 2.0), Some(8.0));
        assert_eq!(xyz("x--y", 1.0, 2.0, 0.0), Some(3.0));
        assert_eq!(xyz("+x", 4.0, 0.0, 0.0), Some(4.0));
        assert_eq!(xyz("x%y", -7.0, 3.0, 0.0), Some(-1.0));
        // A name without brackets takes what follows it.
        assert_eq!(xyz("abs2-x", 5.0, 0.0, 0.0), Some(3.0));
        // Upper case is thrown away with the blanks.
        assert_eq!(xyz("X x Y", 4.0, 0.0, 0.0), Some(4.0));
        assert_eq!(xyz("5.", 0.0, 0.0, 0.0), Some(5.0));
        assert_eq!(xyz(".5+.", 0.0, 0.0, 0.0), Some(0.5));
        assert_eq!(xyz("pi2/pi", 0.0, 0.0, 0.0), Some(2.0));
        assert_eq!(xyz("len(x,y)+len2(x,y)+atan2(z,1)", 3.0, 4.0, 0.0), Some(30.0));
        assert_eq!(xyz("min(x,y)+max(x,y)*10", 3.0, 4.0, 0.0), Some(43.0));
        assert_eq!(xyz("ceil(x)+floor(y)", 0.25, 2.75, 0.0), Some(3.0));
        assert_eq!(xyz("lerp(x,y,z)", 10.0, 20.0, 0.25), Some(12.5));
        // A list of values in brackets is what a function is given, so
        // the brackets may be anywhere around them.
        assert_eq!(xyz("max((x,y))", 1.0, 2.0, 0.0), Some(2.0));
    }

    #[test]
    fn the_guards_of_the_operators_give_nothing_where_the_original_does() {
        assert_eq!(xyz("x/y", 1.0, 0.0, 0.0), Some(0.0));
        assert_eq!(xyz("x/y", 1.0, 1e-8, 0.0), Some(0.0));
        assert_eq!(xyz("x/y", 1.0, 1e-6, 0.0), Some(1.0 / 1e-6f32));
        assert_eq!(xyz("x%y", 1.0, 0.0, 0.0), Some(0.0));
        assert_eq!(xyz("round(x,y)", 5.0, 0.0, 0.0), Some(0.0));
        assert_eq!(xyz("round(x,y)", 5.3, 0.5, 0.0), Some(5.5));
        // Nothing to the power of nothing is nothing; a negative number
        // has no powers below 1, and its whole powers.
        assert_eq!(xyz("x^y", 0.0, 0.0, 0.0), Some(0.0));
        assert_eq!(xyz("x^y", -2.0, 0.5, 0.0), Some(0.0));
        assert_eq!(xyz("x^y", -2.0, 3.0, 0.0), Some(-8.0));
        assert!(xyz("x^y", -2.0, 1.5, 0.0).unwrap().is_nan());
        assert_eq!(xyz("asin(x)+acos(y)", 2.0, -2.0, 0.0), Some(0.0));
        assert!((xyz("asin(x)", 1.0, 0.0, 0.0).unwrap() - std::f32::consts::FRAC_PI_2).abs() < 1e-6);
        assert_eq!(xyz("sqrt(x)+sqrt(y)", -4.0, 9.0, 0.0), Some(3.0));
        assert_eq!(xyz("sgn(x)+sgn(y)*10+sgn(z)*100", 0.0, -0.0, -1.0), Some(-89.0));
        // What is not a number goes through as the original's
        // comparisons let it.
        let nan = f32::NAN;
        assert_eq!(xyz("max(x,y)", nan, 1.0, 0.0), Some(1.0));
        assert!(xyz("max(x,y)", 1.0, nan, 0.0).unwrap().is_nan());
        assert_eq!(xyz("clamp(x,y,z)", nan, 1.0, 2.0), Some(1.0));
        assert_eq!(xyz("sgn(x)+sqrt(x)+asin(x)", nan, 0.0, 0.0), Some(-1.0));
        assert!(xyz("x/y", 1.0, nan, 0.0).unwrap().is_nan());
        assert_eq!(xyz("x/y", 1e30, 1e-10, 0.0), Some(0.0));
        assert_eq!(xyz("x*x", 1e30, 0.0, 0.0), Some(f32::INFINITY));
    }

    #[test]
    fn what_is_no_expression_is_refused() {
        let refused = [
            "", "   ", "SIN(X)", "Sin(x)", "xy", "2x", "2(x)", "sinx", "exp(x)", "x+", "*x", "max(x,y,z)", "max(x)", "round(x)", "(1+2", "((x)",
            "x)", ")", "(", "()", "x,y", "x,,y", "1.2.3", "!x", "x&y", "x|y", "pi22", "atan25", "len2x", "x=1", "e", "1e5", "x y",
        ];
        for text in refused {
            assert_eq!(xyz(text, 1.0, 2.0, 3.0), None, "{text:?}");
        }
        // 32 values fit on the stack and 33 do not.
        let deep = |values: usize| format!("{}x{}", "x+(".repeat(values - 1), ")".repeat(values - 1));
        assert_eq!(xyz(&deep(32), 1.0, 0.0, 0.0), Some(32.0));
        assert_eq!(xyz(&deep(33), 1.0, 0.0, 0.0), None);
        // On/off expressions know no numbers, no arithmetic and no words.
        for text in ["", "1", "x+y", "x&", "&x", "x!y", "xy", "x and y", "not x", "(x", "x)", "x&&y", "x y", "true false", "x,,y", "X"] {
            assert_eq!(on_off(text, [true; 8]), None, "{text:?}");
        }
    }

    #[test]
    fn on_off_expressions_bind_not_before_and_before_or() {
        let (t, f) = (true, false);
        let with = |x: bool, y: bool, z: bool, w: bool| [x, y, z, w, false, false, false, false];
        // The game's own: either but not both.
        for (x, y) in [(f, f), (f, t), (t, f), (t, t)] {
            assert_eq!(on_off("(x&!y)|(!x&y)", with(x, y, f, f)), Some(x != y));
            assert_eq!(on_off("x^y", with(x, y, f, f)), Some(x != y));
        }
        assert_eq!(on_off("x|(y&z)", with(f, t, t, f)), Some(true));
        assert_eq!(on_off("!x&y&!z", with(f, t, f, f)), Some(true));
        assert_eq!(on_off("!x&y&!z", with(f, t, t, f)), Some(false));
        assert_eq!(on_off("x&w|y&w", with(f, t, f, t)), Some(true));
        assert_eq!(on_off("x&w|y&w", with(t, t, f, f)), Some(false));
        assert_eq!(on_off("x|y|z|w|a|b|c|d", [f, f, f, f, f, f, f, t]), Some(true));
        assert_eq!(on_off("x|y|z|w|a|b|c|d", [f; 8]), Some(false));
        assert_eq!(on_off("b&((z&x)|(!z&y)|w|a)", [f, t, f, f, f, t, f, f]), Some(true));
        // `^` binds tighter than `&`, a row of them from the left.
        assert_eq!(on_off("x&y^z", with(f, t, t, f)), Some(false));
        assert_eq!(on_off("x^y^z", with(t, t, t, f)), Some(true));
        assert_eq!(on_off("!!x", with(t, f, f, f)), Some(true));
        assert_eq!(on_off("true&!false", [f; 8]), Some(true));
        assert_eq!(on_off("TRUE | x", with(t, f, f, f)), None);
        assert_eq!(on_off(" x |\ty ", with(f, t, f, f)), Some(true));
    }
}
