//! Fields and grading (IMP-16; design note §9).
//!
//! A field is a scalar function of the point that drives a [`Scalar`](crate::Scalar) (offset
//! distance, shell thickness, lattice wall thickness or strut diameter) through a
//! [`Ramp`](crate::Ramp). Fields enter a graph as [`Node::Field`](crate::Node::Field) nodes:
//!
//! - [`FieldNode::Distance`]: `|d|` of an SDF node (distance to a body; to chosen faces when the
//!   node is a [`MeshSdf`](crate::MeshSdf) of those faces). Lipschitz bound: the node's.
//! - [`FieldNode::Expr`]: a [`FieldExpr`] in `x, y, z` (mm). Lipschitz bound: interval
//!   arithmetic on the expression's gradient over its domain (see [`FieldExpr::lipschitz`]).
//! - [`FieldNode::Image`]: a [`GrayImage`] on a plane, projected along the plane's normal,
//!   bilinear between pixel centres and clamped at the borders. Lipschitz bound: the largest
//!   bilinear slope between neighbouring pixels.
//! - [`FieldNode::Grid`]: a [`SampledGrid`] (FEA results, density), usually
//!   [`GridKind::Scalar`](crate::GridKind::Scalar). Lipschitz bound: from the data.
//!
//! A field is evaluated at the point (and in the frame) of the node that uses it, which is the
//! world frame unless that node sits under a [`Node::Xform`](crate::Node::Xform). Field nodes
//! are not distances: a graph whose root is a field is finished with
//! [`GraphBuilder::finish_field`](crate::GraphBuilder::finish_field).
//!
//! Distance and grid fields run on the GPU; expression and image fields run on the CPU only
//! (`GpuEvaluator::supports` is false; bake them to a scalar grid with
//! [`SampledGrid::bake`] to sample on the GPU).

use std::fmt;
use std::ops::Range;
use std::sync::Arc;

use amg_core::{Aabb3, Point3, Transform, Vec3};
use amg_mesh::iso::ScalarField;
use rayon::prelude::*;

use crate::graph::NodeId;
use crate::grid::SampledGrid;
use crate::interval::Interval;
use crate::{ImplicitError, ImplicitResult};

/// A field node (IMP-16): a scalar function of the point, not a distance.
#[derive(Clone, Debug)]
pub enum FieldNode {
    /// `|d|` of an SDF node.
    Distance {
        /// The SDF node.
        sdf: NodeId,
    },
    /// An expression in `x, y, z` (mm).
    Expr(Arc<FieldExpr>),
    /// A grey image on a plane, projected along the plane's local Z. The image covers
    /// `[−size/2, size/2]` in the plane's local X and Y, with its first row at local `+Y`;
    /// pixel centres carry the pixel values, bilinear in between, clamped outside.
    Image {
        /// The pixels.
        image: Arc<GrayImage>,
        /// Rigid placement of the plane (local Z = projection direction).
        plane_to_world: Transform,
        /// Width and height of the image on the plane, mm.
        size: [f64; 2],
    },
    /// A sampled grid (FEA, density), usually [`GridKind::Scalar`](crate::GridKind::Scalar).
    Grid(Arc<SampledGrid>),
}

// ───────────────────────────── expressions ─────────────────────────────

/// Longest accepted expression source, bytes.
pub const MAX_EXPR_LEN: usize = 16 * 1024;
/// Deepest accepted nesting (parentheses, unary operators, powers, calls).
pub const MAX_EXPR_DEPTH: usize = 64;
/// Sub-boxes per axis of the Lipschitz bound over a finite domain.
const LIPSCHITZ_SPLIT: usize = 8;

/// A [`FieldExpr`] that does not parse: what is wrong and where (byte range in the source).
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
#[error("{msg} (at {}..{})", span.start, span.end)]
pub struct FieldExprError {
    /// Byte range of the offending text in the source (empty at the end of the input).
    pub span: Range<usize>,
    /// What is wrong.
    pub msg: String,
}

fn err<T>(span: Range<usize>, msg: impl Into<String>) -> Result<T, FieldExprError> {
    Err(FieldExprError {
        span,
        msg: msg.into(),
    })
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Func {
    Sin,
    Cos,
    Tan,
    Sqrt,
    Abs,
    Exp,
    Min,
    Max,
    Clamp,
    Hypot2,
    Hypot3,
}

impl Func {
    fn name(self) -> &'static str {
        match self {
            Func::Sin => "sin",
            Func::Cos => "cos",
            Func::Tan => "tan",
            Func::Sqrt => "sqrt",
            Func::Abs => "abs",
            Func::Exp => "exp",
            Func::Min => "min",
            Func::Max => "max",
            Func::Clamp => "clamp",
            Func::Hypot2 | Func::Hypot3 => "hypot",
        }
    }

    fn arity(self) -> usize {
        match self {
            Func::Sin | Func::Cos | Func::Tan | Func::Sqrt | Func::Abs | Func::Exp => 1,
            Func::Min | Func::Max | Func::Hypot2 => 2,
            Func::Clamp | Func::Hypot3 => 3,
        }
    }

    /// The function called `name` with `n` arguments: `Ok(None)` for an unknown name,
    /// `Err(expected)` for a known name with the wrong count.
    fn lookup(name: &str, n: usize) -> Result<Option<Func>, &'static str> {
        let f = match name {
            "sin" => Func::Sin,
            "cos" => Func::Cos,
            "tan" => Func::Tan,
            "sqrt" => Func::Sqrt,
            "abs" => Func::Abs,
            "exp" => Func::Exp,
            "min" => Func::Min,
            "max" => Func::Max,
            "clamp" => Func::Clamp,
            "hypot" => {
                return match n {
                    2 => Ok(Some(Func::Hypot2)),
                    3 => Ok(Some(Func::Hypot3)),
                    _ => Err("2 or 3 arguments"),
                };
            }
            _ => return Ok(None),
        };
        if f.arity() == n {
            Ok(Some(f))
        } else {
            Err(match f.arity() {
                1 => "1 argument",
                2 => "2 arguments",
                _ => "3 arguments",
            })
        }
    }
}

/// One instruction of the postfix program.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Op {
    Const(f64),
    Var(u8),
    Neg,
    Add,
    Sub,
    Mul,
    Div,
    Pow,
    Call(Func),
}

impl Op {
    /// Operands taken from the stack.
    fn arity(self) -> usize {
        match self {
            Op::Const(_) | Op::Var(_) => 0,
            Op::Neg => 1,
            Op::Add | Op::Sub | Op::Mul | Op::Div | Op::Pow => 2,
            Op::Call(f) => f.arity(),
        }
    }
}

/// A parsed point expression (IMP-16): numbers, `x y z` (mm), `pi`, `+ − * / ^` (power,
/// right-associative, binding tighter than unary minus: `-x^2 = −(x²)`), parentheses and the
/// functions `sin cos tan sqrt abs exp` (1 argument), `min max` (2), `clamp(v, lo, hi)` and
/// `hypot` (2 or 3 arguments, `√(a² + b² [+ c²])`).
///
/// Stored as a postfix program with constant subexpressions folded. [`Display`](fmt::Display)
/// prints a canonical form that parses back to the same program (this is what `AMGI` files
/// store). An optional domain box clamps the point before evaluation, which makes any
/// expression whose gradient is bounded on the box Lipschitz everywhere.
#[derive(Clone, Debug, PartialEq)]
pub struct FieldExpr {
    ops: Vec<Op>,
    max_stack: usize,
    domain: Option<Aabb3>,
    lipschitz: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Tok {
    Num(f64),
    Ident,
    Plus,
    Minus,
    Star,
    Slash,
    Caret,
    LParen,
    RParen,
    Comma,
    End,
}

fn describe(t: Tok, text: &str) -> String {
    match t {
        Tok::End => "the end of the expression".to_owned(),
        _ => format!("`{text}`"),
    }
}

struct Lexer<'a> {
    src: &'a str,
    pos: usize,
}

impl Lexer<'_> {
    fn next(&mut self) -> Result<(Tok, Range<usize>), FieldExprError> {
        let b = self.src.as_bytes();
        while self.pos < b.len() && b[self.pos].is_ascii_whitespace() {
            self.pos += 1;
        }
        let start = self.pos;
        let Some(&c) = b.get(start) else {
            return Ok((Tok::End, start..start));
        };
        let one = |t: Tok| Ok((t, start..start + 1));
        let tok = match c {
            b'+' => one(Tok::Plus),
            b'-' => one(Tok::Minus),
            b'*' => one(Tok::Star),
            b'/' => one(Tok::Slash),
            b'^' => one(Tok::Caret),
            b'(' => one(Tok::LParen),
            b')' => one(Tok::RParen),
            b',' => one(Tok::Comma),
            b'0'..=b'9' | b'.' => {
                let mut i = start;
                let digits = |i: &mut usize| {
                    let s = *i;
                    while *i < b.len() && b[*i].is_ascii_digit() {
                        *i += 1;
                    }
                    *i - s
                };
                let mut n = digits(&mut i);
                if i < b.len() && b[i] == b'.' {
                    i += 1;
                    n += digits(&mut i);
                }
                if n == 0 {
                    return err(start..i, "malformed number `.`");
                }
                if i < b.len() && (b[i] == b'e' || b[i] == b'E') {
                    let mut j = i + 1;
                    if j < b.len() && (b[j] == b'+' || b[j] == b'-') {
                        j += 1;
                    }
                    if digits(&mut j) == 0 {
                        return err(
                            start..j,
                            format!("malformed number `{}`", &self.src[start..j]),
                        );
                    }
                    i = j;
                }
                let text = &self.src[start..i];
                let v: f64 = text.parse().map_err(|_| FieldExprError {
                    span: start..i,
                    msg: format!("malformed number `{text}`"),
                })?;
                if !v.is_finite() {
                    return err(start..i, format!("number `{text}` is out of range"));
                }
                Ok((Tok::Num(v), start..i))
            }
            c if c.is_ascii_alphabetic() || c == b'_' => {
                let mut i = start + 1;
                while i < b.len() && (b[i].is_ascii_alphanumeric() || b[i] == b'_') {
                    i += 1;
                }
                Ok((Tok::Ident, start..i))
            }
            _ => {
                let ch = self.src[start..].chars().next().unwrap_or('?');
                return err(
                    start..start + ch.len_utf8(),
                    format!("unexpected character `{ch}`"),
                );
            }
        };
        if let Ok((_, r)) = &tok {
            self.pos = r.end;
        }
        tok
    }
}

struct Parser<'a> {
    src: &'a str,
    lex: Lexer<'a>,
    tok: Tok,
    span: Range<usize>,
    ops: Vec<Op>,
    depth: usize,
}

impl<'a> Parser<'a> {
    fn new(src: &'a str) -> Result<Parser<'a>, FieldExprError> {
        let mut lex = Lexer { src, pos: 0 };
        let (tok, span) = lex.next()?;
        Ok(Parser {
            src,
            lex,
            tok,
            span,
            ops: Vec::new(),
            depth: 0,
        })
    }

    fn bump(&mut self) -> Result<(), FieldExprError> {
        let (t, s) = self.lex.next()?;
        self.tok = t;
        self.span = s;
        Ok(())
    }

    fn text(&self) -> &'a str {
        &self.src[self.span.clone()]
    }

    fn enter(&mut self) -> Result<(), FieldExprError> {
        self.depth += 1;
        if self.depth > MAX_EXPR_DEPTH {
            return err(
                self.span.clone(),
                format!("expression nested more than {MAX_EXPR_DEPTH} levels deep"),
            );
        }
        Ok(())
    }

    /// Pushes `op`, folding it when its operands are constants (a postfix subexpression
    /// that ends in a constant is that constant alone). `span`: the whole subexpression.
    fn push(&mut self, op: Op, span: Range<usize>) -> Result<(), FieldExprError> {
        let n = op.arity();
        let k = self.ops.len();
        if n > 0 && k >= n && self.ops[k - n..].iter().all(|o| matches!(o, Op::Const(_))) {
            let args: Vec<f64> = self.ops[k - n..]
                .iter()
                .map(|o| match o {
                    Op::Const(v) => *v,
                    _ => 0.0,
                })
                .collect();
            let v = apply::<f64>(op, &args);
            if !v.is_finite() {
                return err(
                    span.clone(),
                    format!("`{}` is not a finite number ({v})", self.src[span].trim()),
                );
            }
            self.ops.truncate(k - n);
            self.ops.push(Op::Const(v));
        } else {
            self.ops.push(op);
        }
        Ok(())
    }

    fn expr(&mut self) -> Result<Range<usize>, FieldExprError> {
        let mut s = self.term()?;
        while matches!(self.tok, Tok::Plus | Tok::Minus) {
            let op = if self.tok == Tok::Plus {
                Op::Add
            } else {
                Op::Sub
            };
            self.bump()?;
            let r = self.term()?;
            s = s.start..r.end;
            self.push(op, s.clone())?;
        }
        Ok(s)
    }

    fn term(&mut self) -> Result<Range<usize>, FieldExprError> {
        let mut s = self.unary()?;
        while matches!(self.tok, Tok::Star | Tok::Slash) {
            let op = if self.tok == Tok::Star {
                Op::Mul
            } else {
                Op::Div
            };
            self.bump()?;
            let r = self.unary()?;
            s = s.start..r.end;
            self.push(op, s.clone())?;
        }
        Ok(s)
    }

    fn unary(&mut self) -> Result<Range<usize>, FieldExprError> {
        if matches!(self.tok, Tok::Minus | Tok::Plus) {
            self.enter()?;
            let neg = self.tok == Tok::Minus;
            let start = self.span.start;
            self.bump()?;
            let r = self.unary()?;
            self.depth -= 1;
            let s = start..r.end;
            if neg {
                self.push(Op::Neg, s.clone())?;
            }
            return Ok(s);
        }
        self.power()
    }

    fn power(&mut self) -> Result<Range<usize>, FieldExprError> {
        let base = self.atom()?;
        if self.tok == Tok::Caret {
            self.enter()?;
            self.bump()?;
            let e = self.unary()?;
            self.depth -= 1;
            let s = base.start..e.end;
            self.push(Op::Pow, s.clone())?;
            return Ok(s);
        }
        Ok(base)
    }

    fn expect_operand(&self) -> FieldExprError {
        FieldExprError {
            span: self.span.clone(),
            msg: format!(
                "expected a number, `x`, `y`, `z`, a function or `(`, found {}",
                describe(self.tok, self.text())
            ),
        }
    }

    fn atom(&mut self) -> Result<Range<usize>, FieldExprError> {
        let start = self.span.start;
        match self.tok {
            Tok::Num(v) => {
                let s = self.span.clone();
                self.ops.push(Op::Const(v));
                self.bump()?;
                Ok(s)
            }
            Tok::LParen => {
                self.enter()?;
                let open = self.span.clone();
                self.bump()?;
                self.expr()?;
                if self.tok != Tok::RParen {
                    return err(
                        self.span.clone(),
                        format!(
                            "expected `)` to close the `(` at {}, found {}",
                            open.start,
                            describe(self.tok, self.text())
                        ),
                    );
                }
                let s = start..self.span.end;
                self.bump()?;
                self.depth -= 1;
                Ok(s)
            }
            Tok::Ident => {
                let name = self.text();
                let ident = self.span.clone();
                self.bump()?;
                let var = match name {
                    "x" => Some(Op::Var(0)),
                    "y" => Some(Op::Var(1)),
                    "z" => Some(Op::Var(2)),
                    "pi" => Some(Op::Const(std::f64::consts::PI)),
                    _ => None,
                };
                if let Some(op) = var {
                    if self.tok == Tok::LParen {
                        return err(ident, format!("`{name}` is not a function"));
                    }
                    self.ops.push(op);
                    return Ok(ident);
                }
                let known = Func::lookup(name, 1).is_ok_and(|f| f.is_some())
                    || Func::lookup(name, 1).is_err();
                if self.tok != Tok::LParen {
                    if known {
                        return err(
                            ident,
                            format!("function `{name}` needs arguments: `{name}(…)`"),
                        );
                    }
                    return err(
                        ident,
                        format!("unknown variable `{name}` (use x, y, z or pi)"),
                    );
                }
                if !known {
                    return err(ident, format!("unknown function `{name}`"));
                }
                self.enter()?;
                self.bump()?;
                let mut n = 0usize;
                if self.tok != Tok::RParen {
                    loop {
                        self.expr()?;
                        n += 1;
                        match self.tok {
                            Tok::Comma => self.bump()?,
                            Tok::RParen => break,
                            _ => {
                                return err(
                                    self.span.clone(),
                                    format!(
                                        "expected `,` or `)` in the arguments of `{name}`, found {}",
                                        describe(self.tok, self.text())
                                    ),
                                );
                            }
                        }
                    }
                }
                let s = start..self.span.end;
                self.bump()?;
                self.depth -= 1;
                match Func::lookup(name, n) {
                    Ok(Some(f)) => self.push(Op::Call(f), s.clone())?,
                    Ok(None) => return err(ident, format!("unknown function `{name}`")),
                    Err(expected) => {
                        return err(s, format!("`{name}` takes {expected}, found {n}"));
                    }
                }
                Ok(s)
            }
            _ => Err(self.expect_operand()),
        }
    }
}

impl FieldExpr {
    /// Parses `src` (see the type docs for the grammar). Constant subexpressions are folded;
    /// a constant that is not finite (`1/0`) is an error. No domain: see
    /// [`with_domain`](Self::with_domain).
    ///
    /// # Errors
    /// [`ImplicitError::FieldExpr`] with the byte span of the problem.
    pub fn parse(src: &str) -> ImplicitResult<FieldExpr> {
        Ok(Self::parse_inner(src)?)
    }

    fn parse_inner(src: &str) -> Result<FieldExpr, FieldExprError> {
        if src.len() > MAX_EXPR_LEN {
            return err(
                0..src.len(),
                format!("expression longer than {MAX_EXPR_LEN} bytes"),
            );
        }
        let mut p = Parser::new(src)?;
        if p.tok == Tok::End {
            return err(p.span.clone(), "empty expression");
        }
        p.expr()?;
        if p.tok != Tok::End {
            let what = describe(p.tok, p.text());
            let msg = match p.tok {
                Tok::RParen => format!("unmatched {what}"),
                Tok::Num(_) | Tok::Ident | Tok::LParen => {
                    format!("missing operator before {what} (write `*` for products)")
                }
                _ => format!("unexpected {what}"),
            };
            return err(p.span.clone(), msg);
        }
        let ops = p.ops;
        let mut depth = 0usize;
        let mut max_stack = 0usize;
        for op in &ops {
            depth = depth + 1 - op.arity();
            max_stack = max_stack.max(depth);
        }
        let lipschitz = lipschitz_on(&ops, max_stack, &everything());
        Ok(FieldExpr {
            ops,
            max_stack,
            domain: None,
            lipschitz,
        })
    }

    /// The same expression evaluated at the point clamped into `domain` (constant outside along
    /// each axis), with the Lipschitz bound recomputed over the box.
    ///
    /// # Errors
    /// [`ImplicitError::InvalidValue`] for an empty or non-finite box.
    pub fn with_domain(mut self, domain: Aabb3) -> ImplicitResult<FieldExpr> {
        if domain.is_empty() || !(domain.min.is_finite() && domain.max.is_finite()) {
            return Err(ImplicitError::InvalidValue {
                field: "domain",
                msg: "must be a finite, non-empty box".to_owned(),
            });
        }
        let domain = Aabb3 {
            min: domain.min + Vec3::ZERO,
            max: domain.max + Vec3::ZERO,
        };
        self.domain = Some(domain);
        self.lipschitz = domain_lipschitz(&self.ops, self.max_stack, &domain);
        Ok(self)
    }

    /// The domain box, if any.
    pub fn domain(&self) -> Option<Aabb3> {
        self.domain
    }

    /// Upper bound on the Lipschitz constant (∞ when none could be proved: unbounded
    /// derivatives on the domain, like `x*x` without a domain, `sqrt` or `/` near 0, `tan`
    /// near a pole). Computed by interval arithmetic on the gradient: over the whole space
    /// without a domain, else the largest bound over 8 × 8 × 8 sub-boxes of the domain (or over
    /// the domain at once, whichever is smaller). A graph accepts only finite bounds.
    pub fn lipschitz(&self) -> f64 {
        self.lipschitz
    }

    /// True if the expression does not depend on the point.
    pub fn is_constant(&self) -> bool {
        matches!(self.ops[..], [Op::Const(_)])
    }

    fn clamp(&self, p: [f64; 3]) -> [f64; 3] {
        match &self.domain {
            None => p,
            Some(d) => [0, 1, 2].map(|i| p[i].max(d.min[i]).min(d.max[i])),
        }
    }

    pub(crate) fn eval_arr(&self, p: [f64; 3]) -> f64 {
        let q = self.clamp(p);
        run(&self.ops, self.max_stack, q)
    }

    /// Value at `p`.
    pub fn eval(&self, p: Point3) -> f64 {
        self.eval_arr(p.to_array())
    }

    /// Value and gradient at `p` (forward mode; zero along axes where `p` is outside the
    /// domain). At kinks (`abs`, `min`, `max`) the gradient of one side.
    pub fn eval_grad(&self, p: Point3) -> (f64, Vec3) {
        let q = self.clamp(p.to_array());
        let seed = |i: usize| {
            let mut g = Vec3::ZERO;
            let inside = self
                .domain
                .is_none_or(|d| p[i] >= d.min[i] && p[i] <= d.max[i]);
            if inside {
                g[i] = 1.0;
            }
            Grad { v: q[i], g }
        };
        let r = run(&self.ops, self.max_stack, [seed(0), seed(1), seed(2)]);
        let g = if r.g.is_finite() { r.g } else { Vec3::ZERO };
        (r.v, g)
    }

    /// Conservative range over the box `b`: every value [`eval`](Self::eval) returns for a
    /// point of `b` lies in it (a NaN bound means "unknown").
    pub fn interval(&self, b: &Aabb3) -> Interval {
        if b.is_empty() {
            return Interval::EVERYTHING;
        }
        let iv = |i: usize| {
            let (lo, hi) = match &self.domain {
                None => (b.min[i], b.max[i]),
                Some(d) => (
                    b.min[i].max(d.min[i]).min(d.max[i]),
                    b.max[i].max(d.min[i]).min(d.max[i]),
                ),
            };
            Interval::new(lo, hi)
        };
        let r = run(&self.ops, self.max_stack, [iv(0), iv(1), iv(2)]);
        if r.lo.is_nan() || r.hi.is_nan() {
            return Interval::EVERYTHING;
        }
        r
    }

    /// [`interval`](Self::interval) over the ball `(c, r)`, intersected with
    /// `eval(c) ± L·r`.
    pub(crate) fn interval_ball(&self, c: Point3, r: f64) -> Interval {
        let b = Aabb3 {
            min: c - Vec3::splat(r),
            max: c + Vec3::splat(r),
        };
        let iv = self.interval(&b);
        let v = self.eval(c);
        if !(v.is_finite() && self.lipschitz.is_finite()) {
            return iv;
        }
        let lr = self.lipschitz * r;
        let e = 1e-12 * (1.0 + c.abs().max_element() + r + v.abs());
        iv.intersect(Interval::new(v - lr, v + lr).widened(e))
    }
}

impl fmt::Display for FieldExpr {
    /// Canonical text: parses back to the same program.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        // (text, precedence): 1 sum, 2 product, 3 unary, 4 power, 5 atom.
        let mut st: Vec<(String, u8)> = Vec::new();
        let wrap = |(s, p): (String, u8), min: u8| {
            if p >= min { s } else { format!("({s})") }
        };
        for op in &self.ops {
            let item = match *op {
                Op::Const(v) => {
                    if v.is_sign_negative() {
                        (format!("(-{:?})", -v), 5)
                    } else {
                        (format!("{v:?}"), 5)
                    }
                }
                Op::Var(i) => (["x", "y", "z"][i as usize].to_owned(), 5),
                Op::Neg => {
                    let a = st.pop().unwrap_or_default();
                    (format!("-{}", wrap(a, 3)), 3)
                }
                Op::Add | Op::Sub | Op::Mul | Op::Div | Op::Pow => {
                    let b = st.pop().unwrap_or_default();
                    let a = st.pop().unwrap_or_default();
                    match *op {
                        Op::Add => (format!("{} + {}", wrap(a, 1), wrap(b, 2)), 1),
                        Op::Sub => (format!("{} - {}", wrap(a, 1), wrap(b, 2)), 1),
                        Op::Mul => (format!("{} * {}", wrap(a, 2), wrap(b, 3)), 2),
                        Op::Div => (format!("{} / {}", wrap(a, 2), wrap(b, 3)), 2),
                        _ => (format!("{}^{}", wrap(a, 5), wrap(b, 3)), 4),
                    }
                }
                Op::Call(func) => {
                    let n = func.arity();
                    let args: Vec<String> = st
                        .split_off(st.len().saturating_sub(n))
                        .into_iter()
                        .map(|a| a.0)
                        .collect();
                    (format!("{}({})", func.name(), args.join(", ")), 5)
                }
            };
            st.push(item);
        }
        f.write_str(&st.pop().unwrap_or_default().0)
    }
}

impl ScalarField for FieldExpr {
    fn value(&self, p: Point3) -> f64 {
        self.eval(p)
    }

    fn values(&self, ps: &[Point3], out: &mut [f64]) {
        out.par_iter_mut()
            .zip(ps.par_iter())
            .for_each(|(o, p)| *o = self.eval(*p));
    }

    fn may_cross(&self, b: &Aabb3, iso: f64) -> bool {
        iso.is_nan() || self.interval(b).contains(iso)
    }
}

fn everything() -> Aabb3 {
    Aabb3 {
        min: Point3::NEG_INFINITY,
        max: Point3::INFINITY,
    }
}

// ── evaluation over number types ──────────────────────────────────────────────────────

/// Arithmetic the program runs on: f64 values, values with gradients, intervals and
/// intervals with interval gradients.
trait Num: Copy {
    fn konst(v: f64) -> Self;
    fn add(self, o: Self) -> Self;
    fn sub(self, o: Self) -> Self;
    fn mul(self, o: Self) -> Self;
    fn div(self, o: Self) -> Self;
    fn neg(self) -> Self;
    fn pow(self, o: Self) -> Self;
    fn call1(self, f: Func) -> Self;
    fn min(self, o: Self) -> Self;
    fn max(self, o: Self) -> Self;
    fn hypot(self, o: Self) -> Self;
}

fn apply<T: Num>(op: Op, a: &[T]) -> T {
    match op {
        Op::Const(v) => T::konst(v),
        Op::Var(_) => T::konst(f64::NAN),
        Op::Neg => a[0].neg(),
        Op::Add => a[0].add(a[1]),
        Op::Sub => a[0].sub(a[1]),
        Op::Mul => a[0].mul(a[1]),
        Op::Div => a[0].div(a[1]),
        Op::Pow => a[0].pow(a[1]),
        Op::Call(f) => match f {
            Func::Min => a[0].min(a[1]),
            Func::Max => a[0].max(a[1]),
            Func::Clamp => a[0].max(a[1]).min(a[2]),
            Func::Hypot2 => a[0].hypot(a[1]),
            Func::Hypot3 => a[0].hypot(a[1]).hypot(a[2]),
            _ => a[0].call1(f),
        },
    }
}

fn run<T: Num>(ops: &[Op], max_stack: usize, p: [T; 3]) -> T {
    const N: usize = 32;
    if max_stack <= N {
        let mut st = [T::konst(0.0); N];
        run_on(ops, p, &mut st)
    } else {
        let mut st = vec![T::konst(0.0); max_stack];
        run_on(ops, p, &mut st)
    }
}

#[inline]
fn run_on<T: Num>(ops: &[Op], p: [T; 3], st: &mut [T]) -> T {
    let mut n = 0usize;
    for op in ops {
        match *op {
            Op::Const(v) => {
                st[n] = T::konst(v);
                n += 1;
            }
            Op::Var(i) => {
                st[n] = p[i as usize];
                n += 1;
            }
            op => {
                let k = op.arity();
                let v = apply(op, &st[n - k..n]);
                n -= k;
                st[n] = v;
                n += 1;
            }
        }
    }
    st[0]
}

impl Num for f64 {
    fn konst(v: f64) -> Self {
        v
    }
    fn add(self, o: Self) -> Self {
        self + o
    }
    fn sub(self, o: Self) -> Self {
        self - o
    }
    fn mul(self, o: Self) -> Self {
        self * o
    }
    fn div(self, o: Self) -> Self {
        self / o
    }
    fn neg(self) -> Self {
        -self
    }
    fn pow(self, o: Self) -> Self {
        self.powf(o)
    }
    fn call1(self, f: Func) -> Self {
        match f {
            Func::Sin => self.sin(),
            Func::Cos => self.cos(),
            Func::Tan => self.tan(),
            Func::Sqrt => self.sqrt(),
            Func::Abs => self.abs(),
            Func::Exp => self.exp(),
            _ => f64::NAN,
        }
    }
    fn min(self, o: Self) -> Self {
        // Ties and NaN: the first argument, like the interval and gradient versions.
        if o < self { o } else { self }
    }
    fn max(self, o: Self) -> Self {
        if o > self { o } else { self }
    }
    fn hypot(self, o: Self) -> Self {
        f64::hypot(self, o)
    }
}

/// A value with its gradient with respect to the point.
#[derive(Clone, Copy, Debug)]
struct Grad {
    v: f64,
    g: Vec3,
}

impl Num for Grad {
    fn konst(v: f64) -> Self {
        Grad { v, g: Vec3::ZERO }
    }
    fn add(self, o: Self) -> Self {
        Grad {
            v: self.v + o.v,
            g: self.g + o.g,
        }
    }
    fn sub(self, o: Self) -> Self {
        Grad {
            v: self.v - o.v,
            g: self.g - o.g,
        }
    }
    fn mul(self, o: Self) -> Self {
        Grad {
            v: self.v * o.v,
            g: self.g * o.v + o.g * self.v,
        }
    }
    fn div(self, o: Self) -> Self {
        let v = self.v / o.v;
        Grad {
            v,
            g: (self.g - o.g * v) / o.v,
        }
    }
    fn neg(self) -> Self {
        Grad {
            v: -self.v,
            g: -self.g,
        }
    }
    fn pow(self, o: Self) -> Self {
        let v = self.v.powf(o.v);
        let g = if o.g == Vec3::ZERO {
            self.g * (o.v * self.v.powf(o.v - 1.0))
        } else {
            (o.g * self.v.ln() + self.g * (o.v / self.v)) * v
        };
        Grad { v, g }
    }
    fn call1(self, f: Func) -> Self {
        let (v, d) = match f {
            Func::Sin => (self.v.sin(), self.v.cos()),
            Func::Cos => (self.v.cos(), -self.v.sin()),
            Func::Tan => {
                let t = self.v.tan();
                (t, 1.0 + t * t)
            }
            Func::Sqrt => {
                let s = self.v.sqrt();
                (s, 0.5 / s)
            }
            Func::Abs => (self.v.abs(), if self.v < 0.0 { -1.0 } else { 1.0 }),
            Func::Exp => {
                let e = self.v.exp();
                (e, e)
            }
            _ => (f64::NAN, f64::NAN),
        };
        Grad { v, g: self.g * d }
    }
    fn min(self, o: Self) -> Self {
        if o.v < self.v { o } else { self }
    }
    fn max(self, o: Self) -> Self {
        if o.v > self.v { o } else { self }
    }
    fn hypot(self, o: Self) -> Self {
        let h = self.v.hypot(o.v);
        let g = if h > 0.0 {
            (self.g * self.v + o.g * o.v) / h
        } else {
            Vec3::ZERO
        };
        Grad { v: h, g }
    }
}

// ── intervals ─────────────────────────────────────────────────────────────────────────

const UNKNOWN: Interval = Interval::new(f64::NAN, f64::NAN);

fn is_unknown(a: Interval) -> bool {
    a.lo.is_nan() || a.hi.is_nan()
}

/// `[lo, hi]` widened for a libm function (a few ulp, relative).
fn wide(lo: f64, hi: f64) -> Interval {
    if lo.is_nan() || hi.is_nan() {
        return UNKNOWN;
    }
    let e = |v: f64| 1e-14 * v.abs() + 1e-300;
    Interval::new((lo - e(lo)).next_down(), (hi + e(hi)).next_up())
}

/// Product of two bounds where 0 · ±∞ = 0 (infinite bounds are not attained).
fn mul0(a: f64, b: f64) -> f64 {
    if a == 0.0 || b == 0.0 { 0.0 } else { a * b }
}

fn imul(a: Interval, b: Interval) -> Interval {
    if is_unknown(a) || is_unknown(b) {
        return UNKNOWN;
    }
    let c = [
        mul0(a.lo, b.lo),
        mul0(a.lo, b.hi),
        mul0(a.hi, b.lo),
        mul0(a.hi, b.hi),
    ];
    let lo = c.iter().copied().fold(f64::INFINITY, f64::min);
    let hi = c.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    Interval::round_out(lo, hi)
}

fn idiv(a: Interval, b: Interval) -> Interval {
    if is_unknown(a) || is_unknown(b) || (b.lo <= 0.0 && b.hi >= 0.0) {
        return UNKNOWN;
    }
    let c = [a.lo / b.lo, a.lo / b.hi, a.hi / b.lo, a.hi / b.hi];
    if c.iter().any(|v| v.is_nan()) {
        return UNKNOWN;
    }
    let lo = c.iter().copied().fold(f64::INFINITY, f64::min);
    let hi = c.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    Interval::round_out(lo, hi)
}

fn iadd(a: Interval, b: Interval) -> Interval {
    if is_unknown(a) || is_unknown(b) {
        return UNKNOWN;
    }
    let r = a + b;
    if r.lo.is_nan() || r.hi.is_nan() {
        UNKNOWN
    } else {
        r
    }
}

fn isub(a: Interval, b: Interval) -> Interval {
    iadd(a, -b)
}

/// `a^n` for an integer `n` (as `powf` does it for negative bases).
fn ipowi(a: Interval, n: f64) -> Interval {
    if n == 0.0 {
        return Interval::point(1.0);
    }
    if n < 0.0 && a.lo <= 0.0 && a.hi >= 0.0 {
        return UNKNOWN;
    }
    let even = (n * 0.5).fract() == 0.0;
    let (lo, hi) = (a.lo.powf(n), a.hi.powf(n));
    if even {
        // Decreasing on (−∞, 0], increasing on [0, ∞) for n > 0; mirrored for n < 0.
        if a.lo >= 0.0 || a.hi <= 0.0 {
            wide(lo.min(hi), lo.max(hi))
        } else {
            wide(0.0, lo.max(hi))
        }
    } else if n > 0.0 {
        wide(lo, hi)
    } else {
        // Odd negative: decreasing on each side of 0 (0 not inside here).
        wide(hi, lo)
    }
}

fn ipow(a: Interval, b: Interval) -> Interval {
    if is_unknown(a) || is_unknown(b) {
        return UNKNOWN;
    }
    if b.hi - b.lo == 0.0 && b.lo.fract() == 0.0 && b.lo.abs() < 1e15 {
        return ipowi(a, b.lo);
    }
    if a.lo < 0.0 {
        return UNKNOWN;
    }
    if a.lo == 0.0 && b.lo <= 0.0 {
        return UNKNOWN;
    }
    // a ≥ 0: a^b = exp(b·ln a) and b·ln a is a product of intervals, so the extremes are at
    // the corners.
    let c = [
        a.lo.powf(b.lo),
        a.lo.powf(b.hi),
        a.hi.powf(b.lo),
        a.hi.powf(b.hi),
    ];
    if c.iter().any(|v| v.is_nan()) {
        return UNKNOWN;
    }
    let lo = c.iter().copied().fold(f64::INFINITY, f64::min);
    let hi = c.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    wide(lo, hi)
}

/// Range of a 2π-periodic function over `[lo, hi]`: the endpoint values, plus `1` if a
/// maximum `peak + 2kπ` lies inside and `−1` if a minimum `peak + π + 2kπ` does.
fn itrig(a: Interval, f: fn(f64) -> f64, peak: f64) -> Interval {
    use std::f64::consts::{PI, TAU};
    if is_unknown(a) || !(a.lo.is_finite() && a.hi.is_finite()) || a.hi - a.lo >= TAU {
        return Interval::new(-1.0, 1.0);
    }
    let (y0, y1) = (f(a.lo), f(a.hi));
    let mut lo = y0.min(y1);
    let mut hi = y0.max(y1);
    // Conservative membership tests (a little wider than the interval).
    let slack = 1e-12 * (1.0 + a.lo.abs().max(a.hi.abs()));
    let hits = |c: f64| {
        let k = ((a.lo - slack - c) / TAU).ceil();
        c + k * TAU <= a.hi + slack
    };
    if hits(peak) {
        hi = 1.0;
    }
    if hits(peak + PI) {
        lo = -1.0;
    }
    wide(lo, hi).intersect(Interval::new(-1.0, 1.0))
}

fn icall1(a: Interval, f: Func) -> Interval {
    use std::f64::consts::{FRAC_PI_2, PI};
    if is_unknown(a) {
        return UNKNOWN;
    }
    match f {
        Func::Sin => itrig(a, f64::sin, FRAC_PI_2),
        Func::Cos => itrig(a, f64::cos, 0.0),
        Func::Tan => {
            if !(a.lo.is_finite() && a.hi.is_finite()) || a.hi - a.lo >= PI {
                return UNKNOWN;
            }
            // A pole at π/2 + kπ inside (conservatively) → unknown.
            let slack = 1e-12 * (1.0 + a.lo.abs().max(a.hi.abs()));
            let k = ((a.lo - slack - FRAC_PI_2) / PI).ceil();
            if FRAC_PI_2 + k * PI <= a.hi + slack {
                return UNKNOWN;
            }
            wide(a.lo.tan(), a.hi.tan())
        }
        Func::Sqrt => {
            if a.hi < 0.0 {
                return UNKNOWN;
            }
            wide(a.lo.max(0.0).sqrt(), a.hi.sqrt())
        }
        Func::Abs => a.abs(),
        Func::Exp => wide(a.lo.exp(), a.hi.exp()).intersect(Interval::new(0.0, f64::INFINITY)),
        _ => UNKNOWN,
    }
}

/// Smallest `|v|` over the interval.
fn mig(a: Interval) -> f64 {
    if a.lo > 0.0 {
        a.lo
    } else if a.hi < 0.0 {
        -a.hi
    } else {
        0.0
    }
}

/// Largest `|v|` over the interval.
fn mag(a: Interval) -> f64 {
    a.lo.abs().max(a.hi.abs())
}

fn ihypot(a: Interval, b: Interval) -> Interval {
    if is_unknown(a) || is_unknown(b) {
        return UNKNOWN;
    }
    wide(mig(a).hypot(mig(b)), mag(a).hypot(mag(b)))
}

impl Num for Interval {
    fn konst(v: f64) -> Self {
        Interval::point(v)
    }
    fn add(self, o: Self) -> Self {
        iadd(self, o)
    }
    fn sub(self, o: Self) -> Self {
        isub(self, o)
    }
    fn mul(self, o: Self) -> Self {
        imul(self, o)
    }
    fn div(self, o: Self) -> Self {
        idiv(self, o)
    }
    fn neg(self) -> Self {
        -self
    }
    fn pow(self, o: Self) -> Self {
        ipow(self, o)
    }
    fn call1(self, f: Func) -> Self {
        icall1(self, f)
    }
    fn min(self, o: Self) -> Self {
        if is_unknown(self) || is_unknown(o) {
            return UNKNOWN;
        }
        Interval::min(self, o)
    }
    fn max(self, o: Self) -> Self {
        if is_unknown(self) || is_unknown(o) {
            return UNKNOWN;
        }
        Interval::max(self, o)
    }
    fn hypot(self, o: Self) -> Self {
        ihypot(self, o)
    }
}

/// An interval value with interval bounds on its gradient (for the Lipschitz bound).
#[derive(Clone, Copy, Debug)]
struct IGrad {
    v: Interval,
    g: [Interval; 3],
}

fn hull(a: Interval, b: Interval) -> Interval {
    if is_unknown(a) || is_unknown(b) {
        return UNKNOWN;
    }
    Interval::new(a.lo.min(b.lo), a.hi.max(b.hi))
}

fn sym(m: f64) -> Interval {
    if m.is_nan() {
        UNKNOWN
    } else {
        Interval::new(-m, m)
    }
}

impl IGrad {
    fn map_g(self, f: impl Fn(Interval) -> Interval) -> [Interval; 3] {
        self.g.map(f)
    }
}

impl Num for IGrad {
    fn konst(v: f64) -> Self {
        IGrad {
            v: Interval::point(v),
            g: [Interval::point(0.0); 3],
        }
    }
    fn add(self, o: Self) -> Self {
        IGrad {
            v: iadd(self.v, o.v),
            g: [0, 1, 2].map(|i| iadd(self.g[i], o.g[i])),
        }
    }
    fn sub(self, o: Self) -> Self {
        IGrad {
            v: isub(self.v, o.v),
            g: [0, 1, 2].map(|i| isub(self.g[i], o.g[i])),
        }
    }
    fn mul(self, o: Self) -> Self {
        IGrad {
            v: imul(self.v, o.v),
            g: [0, 1, 2].map(|i| iadd(imul(self.g[i], o.v), imul(o.g[i], self.v))),
        }
    }
    fn div(self, o: Self) -> Self {
        let v = idiv(self.v, o.v);
        IGrad {
            v,
            g: [0, 1, 2].map(|i| idiv(isub(self.g[i], imul(o.g[i], v)), o.v)),
        }
    }
    fn neg(self) -> Self {
        IGrad {
            v: -self.v,
            g: self.map_g(|g| -g),
        }
    }
    fn pow(self, o: Self) -> Self {
        let v = ipow(self.v, o.v);
        let const_exp = o.v.hi - o.v.lo == 0.0 && o.g.iter().all(|g| g.lo == 0.0 && g.hi == 0.0);
        let g = if const_exp {
            let n = o.v.lo;
            if n == 0.0 {
                [Interval::point(0.0); 3]
            } else {
                // n · a^(n−1) · a'.
                let d = imul(Interval::point(n), ipow(self.v, Interval::point(n - 1.0)));
                self.map_g(|g| imul(d, g))
            }
        } else {
            // a^b · (ln a · b' + b / a · a'), a > 0.
            if self.v.lo.is_nan() || self.v.lo <= 0.0 {
                [UNKNOWN; 3]
            } else {
                let ln = wide(self.v.lo.ln(), self.v.hi.ln());
                let q = idiv(o.v, self.v);
                [0, 1, 2].map(|i| imul(v, iadd(imul(ln, o.g[i]), imul(q, self.g[i]))))
            }
        };
        IGrad { v, g }
    }
    fn call1(self, f: Func) -> Self {
        let v = icall1(self.v, f);
        let g = match f {
            Func::Sin => {
                let d = icall1(self.v, Func::Cos);
                self.map_g(|g| imul(d, g))
            }
            Func::Cos => {
                let d = -icall1(self.v, Func::Sin);
                self.map_g(|g| imul(d, g))
            }
            Func::Tan => {
                let d = iadd(Interval::point(1.0), ipowi(v, 2.0));
                self.map_g(|g| imul(d, g))
            }
            Func::Sqrt => {
                let two_s = imul(Interval::point(2.0), v);
                self.map_g(|g| idiv(g, two_s))
            }
            Func::Abs => {
                if self.v.lo >= 0.0 {
                    self.g
                } else if self.v.hi <= 0.0 {
                    self.map_g(|g| -g)
                } else {
                    self.map_g(|g| sym(mag(g)))
                }
            }
            Func::Exp => self.map_g(|g| imul(v, g)),
            _ => [UNKNOWN; 3],
        };
        IGrad { v, g }
    }
    fn min(self, o: Self) -> Self {
        let v = Num::min(self.v, o.v);
        let g = if self.v.hi < o.v.lo {
            self.g
        } else if o.v.hi < self.v.lo {
            o.g
        } else {
            [0, 1, 2].map(|i| hull(self.g[i], o.g[i]))
        };
        IGrad { v, g }
    }
    fn max(self, o: Self) -> Self {
        let v = Num::max(self.v, o.v);
        let g = if self.v.lo > o.v.hi {
            self.g
        } else if o.v.lo > self.v.hi {
            o.g
        } else {
            [0, 1, 2].map(|i| hull(self.g[i], o.g[i]))
        };
        IGrad { v, g }
    }
    fn hypot(self, o: Self) -> Self {
        // ∂h = (a·a' + b·b') / h, and |(a, b)| / h ≤ 1, so |∂h| ≤ √(a'² + b'²) per axis.
        IGrad {
            v: ihypot(self.v, o.v),
            g: [0, 1, 2].map(|i| sym(mag(self.g[i]).hypot(mag(o.g[i])))),
        }
    }
}

/// Lipschitz bound of the program over the box `b` (∞ when unknown).
fn lipschitz_on(ops: &[Op], max_stack: usize, b: &Aabb3) -> f64 {
    let var = |i: usize| {
        let mut g = [Interval::point(0.0); 3];
        g[i] = Interval::point(1.0);
        IGrad {
            v: Interval::new(b.min[i], b.max[i]),
            g,
        }
    };
    let r = run(ops, max_stack, [var(0), var(1), var(2)]);
    let mut s = 0.0f64;
    for g in r.g {
        if is_unknown(g) {
            return f64::INFINITY;
        }
        let m = mag(g);
        s += m * m;
    }
    let l = s.sqrt() * (1.0 + 1e-12);
    if l.is_nan() {
        f64::INFINITY
    } else {
        l.next_up()
    }
}

fn domain_lipschitz(ops: &[Op], max_stack: usize, d: &Aabb3) -> f64 {
    let whole = lipschitz_on(ops, max_stack, d);
    let n = LIPSCHITZ_SPLIT;
    let step = (d.max - d.min) / n as f64;
    let split = (0..n * n * n)
        .into_par_iter()
        .map(|k| {
            let (i, j, l) = (k % n, (k / n) % n, k / (n * n));
            let lo = |c: usize, a: f64, s: f64, m: f64| if c == 0 { m } else { a + s * c as f64 };
            let hi = |c: usize, a: f64, s: f64, m: f64| {
                if c + 1 == n {
                    m
                } else {
                    a + s * (c + 1) as f64
                }
            };
            let b = Aabb3 {
                min: Point3::new(
                    lo(i, d.min.x, step.x, d.min.x),
                    lo(j, d.min.y, step.y, d.min.y),
                    lo(l, d.min.z, step.z, d.min.z),
                ),
                max: Point3::new(
                    hi(i, d.min.x, step.x, d.max.x),
                    hi(j, d.min.y, step.y, d.max.y),
                    hi(l, d.min.z, step.z, d.max.z),
                ),
            };
            // Neighbouring boxes share faces exactly: widen by an ulp so rounding of the
            // split points cannot leave a gap.
            let b = Aabb3 {
                min: b.min.map(f64::next_down).max(d.min),
                max: b.max.map(f64::next_up).min(d.max),
            };
            lipschitz_on(ops, max_stack, &b)
        })
        .reduce(|| 0.0, f64::max);
    whole.min(split)
}

// ───────────────────────────── images ─────────────────────────────

/// Most pixels a [`GrayImage`] may have.
pub const MAX_IMAGE_PIXELS: usize = 1 << 28;

/// A grey image: values in `[0, 1]`, row-major, first row on top.
#[derive(Clone, PartialEq)]
pub struct GrayImage {
    /// Pixels per row, ≥ 1.
    pub width: u32,
    /// Rows, ≥ 1.
    pub height: u32,
    /// `width × height` values in `[0, 1]`, row-major.
    pub pixels: Vec<f32>,
}

impl fmt::Debug for GrayImage {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("GrayImage")
            .field("width", &self.width)
            .field("height", &self.height)
            .field("pixels", &self.pixels.len())
            .finish()
    }
}

impl GrayImage {
    /// A validated image.
    ///
    /// # Errors
    /// [`ImplicitError::InvalidValue`] for an empty image, a pixel count other than
    /// `width × height` (or above [`MAX_IMAGE_PIXELS`]) or a pixel outside `[0, 1]`.
    pub fn new(width: u32, height: u32, pixels: Vec<f32>) -> ImplicitResult<GrayImage> {
        let g = GrayImage {
            width,
            height,
            pixels,
        };
        g.validate()?;
        Ok(g)
    }

    pub(crate) fn validate(&self) -> ImplicitResult<()> {
        let bad = |msg: String| ImplicitError::InvalidValue {
            field: "image",
            msg,
        };
        let n = (self.width as usize).checked_mul(self.height as usize);
        match n {
            Some(n) if (1..=MAX_IMAGE_PIXELS).contains(&n) && n == self.pixels.len() => {}
            _ => {
                return Err(bad(format!(
                    "{} × {} image with {} pixels (1 to {MAX_IMAGE_PIXELS}, width × height)",
                    self.width,
                    self.height,
                    self.pixels.len()
                )));
            }
        }
        if let Some(v) = self.pixels.iter().find(|v| !(0.0..=1.0).contains(*v)) {
            return Err(bad(format!("pixel value {v} is outside [0, 1]")));
        }
        Ok(())
    }

    /// The pixel in column `i`, row `j` (row 0 on top).
    pub fn pixel(&self, i: u32, j: u32) -> f32 {
        self.pixels[j as usize * self.width as usize + i as usize]
    }

    /// blake3 of the size and pixel bits, truncated to 64 bits.
    pub fn content_hash(&self) -> u64 {
        let mut h = blake3::Hasher::new();
        h.update(b"AMGIMG1");
        h.update(&self.width.to_le_bytes());
        h.update(&self.height.to_le_bytes());
        if cfg!(target_endian = "little") {
            // The same bytes as the per-pixel little-endian loop below, in one update.
            h.update(bytemuck::cast_slice(&self.pixels));
        } else {
            for p in &self.pixels {
                h.update(&p.to_bits().to_le_bytes());
            }
        }
        let mut b = [0u8; 8];
        b.copy_from_slice(&h.finalize().as_bytes()[..8]);
        u64::from_le_bytes(b)
    }

    /// Lipschitz bound of the bilinear interpolation with pixel pitches `px`, `py` (mm):
    /// the largest per-cell `√((Δx/px)² + (Δy/py)²)`, Δ the largest neighbour difference of
    /// the cell along each axis.
    fn lipschitz(&self, px: f64, py: f64) -> f64 {
        let (w, h) = (self.width as usize, self.height as usize);
        let p = |i: usize, j: usize| f64::from(self.pixels[j * w + i]);
        let rows = h.saturating_sub(1).max(1);
        let l = (0..rows)
            .into_par_iter()
            .map(|j| {
                let j1 = (j + 1).min(h - 1);
                let cols = w.saturating_sub(1).max(1);
                let mut m = 0.0f64;
                for i in 0..cols {
                    let i1 = (i + 1).min(w - 1);
                    let dx = (p(i1, j) - p(i, j)).abs().max((p(i1, j1) - p(i, j1)).abs());
                    let dy = (p(i, j1) - p(i, j)).abs().max((p(i1, j1) - p(i1, j)).abs());
                    m = m.max((dx / px).hypot(dy / py));
                }
                m
            })
            .reduce(|| 0.0, f64::max);
        (l * (1.0 + 1e-12)).next_up()
    }

    fn range(&self) -> Interval {
        let (lo, hi) = self
            .pixels
            .par_iter()
            .fold(
                || (f32::INFINITY, f32::NEG_INFINITY),
                |(lo, hi), v| (lo.min(*v), hi.max(*v)),
            )
            .reduce(
                || (f32::INFINITY, f32::NEG_INFINITY),
                |a, b| (a.0.min(b.0), a.1.max(b.1)),
            );
        Interval::new(f64::from(lo), f64::from(hi))
    }
}

/// Lipschitz bound of an image field of physical `size` (mm).
pub(crate) fn image_lipschitz(image: &GrayImage, size: [f64; 2]) -> f64 {
    image.lipschitz(
        size[0] / f64::from(image.width),
        size[1] / f64::from(image.height),
    )
}

/// An image field ready to evaluate (the tape payload of [`FieldNode::Image`]).
#[derive(Debug)]
pub(crate) struct ImageField {
    image: Arc<GrayImage>,
    world_to_plane: Transform,
    size: [f64; 2],
    lipschitz: f64,
    range: Interval,
}

impl ImageField {
    pub(crate) fn new(image: Arc<GrayImage>, plane_to_world: &Transform, size: [f64; 2]) -> Self {
        let px = size[0] / f64::from(image.width);
        let py = size[1] / f64::from(image.height);
        ImageField {
            lipschitz: image.lipschitz(px, py),
            range: image.range(),
            image,
            world_to_plane: plane_to_world.inverse(),
            size,
        }
    }

    pub(crate) fn eval(&self, p: [f64; 3]) -> f64 {
        let q = self.world_to_plane.transform_point3(Point3::from_array(p));
        let (w, h) = (self.image.width as usize, self.image.height as usize);
        // Pixel-centre coordinates: column u, row v (row 0 at local +Y).
        let u = q.x * (w as f64 / self.size[0]) + (0.5 * w as f64 - 0.5);
        let v = (0.5 * h as f64 - 0.5) - q.y * (h as f64 / self.size[1]);
        let axis = |c: f64, n: usize| -> (usize, usize, f64) {
            if n == 1 || c.is_nan() {
                return (0, 0, 0.0);
            }
            let c = c.clamp(0.0, (n - 1) as f64);
            let i0 = (c.floor() as usize).min(n - 2);
            (i0, i0 + 1, c - i0 as f64)
        };
        let (i0, i1, tu) = axis(u, w);
        let (j0, j1, tv) = axis(v, h);
        let px = |i: usize, j: usize| f64::from(self.image.pixels[j * w + i]);
        let top = px(i0, j0) + (px(i1, j0) - px(i0, j0)) * tu;
        let bot = px(i0, j1) + (px(i1, j1) - px(i0, j1)) * tu;
        if q.is_nan() {
            return f64::NAN;
        }
        top + (bot - top) * tv
    }

    pub(crate) fn interval_ball(&self, c: Point3, r: f64) -> Interval {
        let v = self.eval(c.to_array());
        let lr = self.lipschitz * r;
        let e = 1e-12 * (1.0 + c.abs().max_element() + r);
        self.range
            .widened(1e-15)
            .intersect(Interval::new(v - lr, v + lr).widened(e))
    }
}

#[cfg(test)]
#[allow(clippy::float_cmp, reason = "exact values in tests")]
mod tests {
    use super::*;

    #[test]
    fn folding_and_canonical_text() {
        let e = FieldExpr::parse("2*pi + x*(1+1)").unwrap();
        assert_eq!(
            e.to_string(),
            format!("{:?} + x * 2.0", 2.0 * std::f64::consts::PI)
        );
        let back = FieldExpr::parse(&e.to_string()).unwrap();
        assert_eq!(back, e);
        assert!(FieldExpr::parse("3").unwrap().is_constant());
    }

    #[test]
    fn lipschitz_of_linear_and_trig_expressions() {
        let e = FieldExpr::parse("0.5 + z/40").unwrap();
        assert!((e.lipschitz() - 1.0 / 40.0).abs() < 1e-12);
        let e = FieldExpr::parse("sin(x) + cos(y)").unwrap();
        assert!(e.lipschitz() <= 2f64.sqrt() + 1e-9);
        assert!(FieldExpr::parse("x*x").unwrap().lipschitz().is_infinite());
        let d = Aabb3::new(Point3::splat(-1.0), Point3::splat(1.0));
        let e = FieldExpr::parse("x*x").unwrap().with_domain(d).unwrap();
        assert!(e.lipschitz() <= 2.0 + 1e-9, "{}", e.lipschitz());
        let e = FieldExpr::parse("hypot(x, y)").unwrap();
        assert!(e.lipschitz() <= 2f64.sqrt() + 1e-9);
    }

    #[test]
    fn image_field_is_bilinear() {
        let img = Arc::new(GrayImage::new(2, 2, vec![0.0, 1.0, 0.5, 0.25]).unwrap());
        let f = ImageField::new(img, &Transform::IDENTITY, [2.0, 2.0]);
        // Centres at (±0.5, ±0.5); first row at +y.
        assert_eq!(f.eval([-0.5, 0.5, 3.0]), 0.0);
        assert_eq!(f.eval([0.5, 0.5, 0.0]), 1.0);
        assert_eq!(f.eval([-0.5, -0.5, 0.0]), 0.5);
        assert_eq!(f.eval([0.5, -0.5, 0.0]), 0.25);
        assert_eq!(f.eval([0.0, 0.5, 0.0]), 0.5);
        assert_eq!(f.eval([-9.0, 9.0, 0.0]), 0.0);
        assert!((f.lipschitz - 1.25).abs() < 1e-9);
    }
}
