//! Formulas of conversions.

/// A formula with one variable.
///
/// Before version 1.60 of the standard, `^` is a power and `&`, `|` and `~` are logical. Since
/// then, all of them work on bits.
#[derive(Debug, Clone)]
pub struct Formula {
    text: String,
    old: bool,
    root: Node,
}

impl PartialEq for Formula {
    fn eq(&self, other: &Self) -> bool {
        (&self.text, self.old) == (&other.text, other.old)
    }
}

#[derive(Debug, Clone)]
enum Node {
    Number(f64),
    Variable,
    Unary(Unary, Box<Node>),
    Binary(Binary, Box<Node>, Box<Node>),
    Call(Function, Vec<Node>),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Unary {
    Minus,
    Not,
    Invert,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Binary {
    Or,
    And,
    BitOr,
    BitXor,
    BitAnd,
    Equal,
    NotEqual,
    Less,
    LessEqual,
    Greater,
    GreaterEqual,
    ShiftLeft,
    ShiftRight,
    Add,
    Subtract,
    Multiply,
    Divide,
    Remainder,
    Power,
}

impl Binary {
    /// As in C. A power binds most.
    const fn strength(self) -> u8 {
        match self {
            Self::Or => 1,
            Self::And => 2,
            Self::BitOr => 3,
            Self::BitXor => 4,
            Self::BitAnd => 5,
            Self::Equal | Self::NotEqual => 6,
            Self::Less | Self::LessEqual | Self::Greater | Self::GreaterEqual => 7,
            Self::ShiftLeft | Self::ShiftRight => 8,
            Self::Add | Self::Subtract => 9,
            Self::Multiply | Self::Divide | Self::Remainder => 10,
            Self::Power => 12,
        }
    }
}

type Function = fn(f64, f64) -> f64;

/// Names, how many parameters they have, and what they do. The order is that in which they are
/// looked for, so longer names are first.
const FUNCTIONS: &[(&str, usize, Function)] = &[
    ("abs", 1, |x, _| x.abs()),
    ("sin", 1, |x, _| x.sin()),
    ("cos", 1, |x, _| x.cos()),
    ("tan", 1, |x, _| x.tan()),
    ("asin", 1, |x, _| x.asin()),
    ("acos", 1, |x, _| x.acos()),
    ("atan", 1, |x, _| x.atan()),
    ("arcsin", 1, |x, _| x.asin()),
    ("arccos", 1, |x, _| x.acos()),
    ("arctan", 1, |x, _| x.atan()),
    ("sinh", 1, |x, _| x.sinh()),
    ("cosh", 1, |x, _| x.cosh()),
    ("tanh", 1, |x, _| x.tanh()),
    ("exp", 1, |x, _| x.exp()),
    ("log", 1, |x, _| x.ln()),
    ("ln", 1, |x, _| x.ln()),
    ("log10", 1, |x, _| x.log10()),
    ("sqrt", 1, |x, _| x.sqrt()),
    ("pow", 2, f64::powf),
];

const MAX_DEPTH: u32 = 100;

impl Formula {
    /// Reads a formula. `old` is whether it is from before version 1.60.
    pub(crate) fn parse(text: &str, old: bool) -> Result<Self, String> {
        let mut parser = Parser {
            rest: text,
            old,
            depth: 0,
        };
        let root = parser.expression(0);
        let root = root.and_then(|root| match parser.peek() {
            None => Ok(root),
            Some(c) => Err(format!("unexpected `{c}`")),
        });
        match root {
            Ok(root) => Ok(Self {
                text: text.to_owned(),
                old,
                root,
            }),
            Err(e) => Err(format!("the formula `{text}` can't be read: {e}")),
        }
    }

    /// As it is in the file.
    pub fn text(&self) -> &str {
        &self.text
    }

    /// Its result for this value. It may be infinite, or not a number.
    pub fn evaluate(&self, x: f64) -> f64 {
        evaluate(&self.root, x)
    }
}

fn evaluate(node: &Node, x: f64) -> f64 {
    let truth = |value: bool| if value { 1.0 } else { 0.0 };
    match node {
        Node::Number(value) => *value,
        Node::Variable => x,
        Node::Unary(operator, value) => {
            let value = evaluate(value, x);
            match operator {
                Unary::Minus => -value,
                Unary::Not => truth(value == 0.0),
                Unary::Invert => bits(value, 0.0, |a, _| !a),
            }
        }
        Node::Call(function, values) => {
            let mut values = values.iter().map(|value| evaluate(value, x));
            let first = values.next().unwrap_or(0.0);
            function(first, values.next().unwrap_or(0.0))
        }
        Node::Binary(operator, a, b) => {
            let (a, b) = (evaluate(a, x), evaluate(b, x));
            #[allow(clippy::float_cmp)] // That is what the formula asks for.
            match operator {
                Binary::Or => truth(a != 0.0 || b != 0.0),
                Binary::And => truth(a != 0.0 && b != 0.0),
                Binary::BitOr => bits(a, b, |a, b| a | b),
                Binary::BitXor => bits(a, b, |a, b| a ^ b),
                Binary::BitAnd => bits(a, b, |a, b| a & b),
                Binary::Equal => truth(a == b),
                Binary::NotEqual => truth(a != b),
                Binary::Less => truth(a < b),
                Binary::LessEqual => truth(a <= b),
                Binary::Greater => truth(a > b),
                Binary::GreaterEqual => truth(a >= b),
                Binary::ShiftLeft => bits(a, b, |a, b| {
                    u32::try_from(b).map_or(0, |b| a.checked_shl(b).unwrap_or(0))
                }),
                Binary::ShiftRight => bits(a, b, |a, b| {
                    let rest = if a < 0 { -1 } else { 0 };
                    u32::try_from(b).map_or(0, |b| a.checked_shr(b).unwrap_or(rest))
                }),
                Binary::Add => a + b,
                Binary::Subtract => a - b,
                Binary::Multiply => a * b,
                Binary::Divide => a / b,
                Binary::Remainder => a % b,
                Binary::Power => a.powf(b),
            }
        }
    }
}

/// Works on whole numbers.
#[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
fn bits(a: f64, b: f64, operation: impl Fn(i64, i64) -> i64) -> f64 {
    operation(a as i64, b as i64) as f64
}

struct Parser<'a> {
    rest: &'a str,
    old: bool,
    depth: u32,
}

impl Parser<'_> {
    fn peek(&mut self) -> Option<char> {
        self.rest = self.rest.trim_start();
        self.rest.chars().next()
    }

    fn take(&mut self, text: &str) -> bool {
        self.peek();
        match self.rest.strip_prefix(text) {
            Some(rest) => {
                self.rest = rest;
                true
            }
            None => false,
        }
    }

    fn operator(&mut self) -> Option<(Binary, usize)> {
        self.peek();
        // Longer ones first.
        let operators = [
            ("||", Binary::Or),
            ("&&", Binary::And),
            ("==", Binary::Equal),
            ("!=", Binary::NotEqual),
            ("<<", Binary::ShiftLeft),
            (">>", Binary::ShiftRight),
            ("<=", Binary::LessEqual),
            (">=", Binary::GreaterEqual),
            ("**", Binary::Power),
            ("<", Binary::Less),
            (">", Binary::Greater),
            ("=", Binary::Equal),
            ("|", if self.old { Binary::Or } else { Binary::BitOr }),
            (
                "&",
                if self.old {
                    Binary::And
                } else {
                    Binary::BitAnd
                },
            ),
            (
                "^",
                if self.old {
                    Binary::Power
                } else {
                    Binary::BitXor
                },
            ),
            ("+", Binary::Add),
            ("-", Binary::Subtract),
            ("*", Binary::Multiply),
            ("/", Binary::Divide),
            ("%", Binary::Remainder),
        ];
        let found = operators
            .iter()
            .find(|(text, _)| self.rest.starts_with(text));
        found.map(|(text, operator)| (*operator, text.len()))
    }

    fn expression(&mut self, strength: u8) -> Result<Node, String> {
        self.depth += 1;
        if self.depth > MAX_DEPTH {
            return Err("it is too deep".to_owned());
        }
        let mut left = self.value()?;
        let mut count = 0;
        while let Some((operator, len)) = self.operator() {
            if operator.strength() < strength.max(1) {
                break;
            }
            // Each makes the tree deeper, too.
            count += 1;
            if count > 1000 {
                return Err("it is too long".to_owned());
            }
            self.rest = &self.rest[len..];
            // A power applies from the right, all others from the left.
            let next = operator.strength() + u8::from(operator != Binary::Power);
            let right = self.expression(next)?;
            left = Node::Binary(operator, Box::new(left), Box::new(right));
        }
        self.depth -= 1;
        Ok(left)
    }

    fn value(&mut self) -> Result<Node, String> {
        let unary = |parser: &mut Self, operator| {
            // Only a power binds more.
            let value = parser.expression(11)?;
            Ok(Node::Unary(operator, Box::new(value)))
        };
        let Some(first) = self.peek() else {
            return Err("it ends too early".to_owned());
        };
        if self.take("(") {
            let inner = self.expression(0)?;
            return self.closed(inner);
        }
        if self.take("-") {
            return unary(self, Unary::Minus);
        }
        if self.take("+") {
            return self.expression(11);
        }
        if self.take("!") {
            return unary(self, Unary::Not);
        }
        if self.take("~") {
            let invert = if self.old { Unary::Not } else { Unary::Invert };
            return unary(self, invert);
        }
        if first.is_ascii_digit() || first == '.' {
            return self.number();
        }
        let len = self
            .rest
            .find(|c: char| !c.is_ascii_alphanumeric() && c != '_')
            .unwrap_or(self.rest.len());
        let (name, rest) = self.rest.split_at(len);
        let lower = name.to_ascii_lowercase();
        if name.is_empty() {
            return Err(format!("unexpected `{first}`"));
        }
        self.rest = rest;
        if matches!(&*lower, "x" | "x1") {
            return Ok(Node::Variable);
        }
        if lower == "pi" {
            return Ok(Node::Number(std::f64::consts::PI));
        }
        let function = FUNCTIONS.iter().find(|(name, ..)| *name == lower);
        let Some(&(_, count, function)) = function else {
            return Err(format!("`{name}` isn't known"));
        };
        if !self.take("(") {
            return Err(format!("`{name}` needs brackets"));
        }
        let mut values = vec![self.expression(0)?];
        while values.len() < count && self.take(",") {
            values.push(self.expression(0)?);
        }
        if values.len() < count {
            return Err(format!("`{name}` needs {count} values"));
        }
        self.closed(Node::Call(function, values))
    }

    fn closed(&mut self, node: Node) -> Result<Node, String> {
        if self.take(")") {
            Ok(node)
        } else {
            Err("a bracket isn't closed".to_owned())
        }
    }

    fn number(&mut self) -> Result<Node, String> {
        let bytes = self.rest.as_bytes();
        let hexadecimal = bytes.len() > 1 && bytes[0] == b'0' && bytes[1] | 0x20 == b'x';
        let mut len = if hexadecimal { 2 } else { 0 };
        while let Some(&byte) = bytes.get(len) {
            let exponent = !hexadecimal
                && matches!(byte, b'+' | b'-')
                && len > 0
                && bytes[len - 1] | 0x20 == b'e';
            if !byte.is_ascii_alphanumeric() && byte != b'.' && !exponent {
                break;
            }
            len += 1;
        }
        let (text, rest) = self.rest.split_at(len);
        self.rest = rest;
        crate::tree::number(text)
            .map(Node::Number)
            .ok_or_else(|| format!("`{text}` isn't a number"))
    }
}

#[cfg(test)]
mod tests {
    use super::Formula;

    #[track_caller]
    fn check(text: &str, old: bool, x: f64, expected: f64) {
        let result = Formula::parse(text, old).unwrap().evaluate(x);
        assert!((result - expected).abs() < 1e-9, "{text}: {result}");
    }

    #[test]
    fn formulas() {
        check("X1 * 2 + 1", false, 3.0, 7.0);
        check("1+2*X-6/3", false, 3.0, 5.0);
        check("-X1**2", false, 3.0, -9.0);
        check("2**3**2", false, 0.0, 512.0);
        check("10-4-3", false, 0.0, 3.0);
        check("(X1 & 0xF0) >> 4", false, 171.0, 10.0);
        check("X1 ^ 2", false, 3.0, 1.0);
        check("X1 ^ 2", true, 3.0, 9.0);
        check("X1 & 2", true, 4.0, 1.0);
        check("~X1", false, 0.0, -1.0);
        check("~X1", true, 0.0, 1.0);
        check("sqrt(x1) + Pow(2, 1.5e+0) * 0", false, 16.0, 4.0);
        check("X1 > 2 && !(X1 == 3)", false, 4.0, 1.0);
        check("1 << 70", false, 0.0, 0.0);
        check("arctan(tan(1)) + ln(exp(2)) + log10(100)", false, 0.0, 5.0);
    }

    #[test]
    fn mistakes() {
        for text in [
            "", "X1 +", "(X1", "X2", "sin X1", "pow(1)", "1 2", "0xZ", "ä", "sysc(a)",
        ] {
            assert!(Formula::parse(text, false).is_err(), "{text}");
        }
        assert!(Formula::parse(&"(".repeat(100_000), false).is_err());
        assert!(Formula::parse(&"-".repeat(100_000), false).is_err());
        assert!(Formula::parse(&"1+".repeat(100_000), false).is_err());
    }
}
