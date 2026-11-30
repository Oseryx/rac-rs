//! Abstract Syntax Tree for the MELFA-BASIC V robot scripting subset.
//!
//! Grounded in the Mitsubishi / Festo *MELFA-BASIC V Handbook* (v1.1):
//! - Position coordinates `(X, Y, Z, A, B, C)` are expressed in Z-up Base Frame `(mm, deg)`
//!   with Roll-Pitch-Yaw extrinsic XYZ / intrinsic ZYX convention $R = R_z(C)\,R_y(B)\,R_x(A)$.
//! - Pose addition `P1 + P2` offsets coordinates in WORLD space; pose multiplication `P1 * P2`
//!   post-multiplies $SE(3)$ transforms in local TOOL space; `, <z_mm>` shifts along TOOL-Z.

/// Canonicalizes a position variable identifier (`"p01"` -> `"P1"`, `"phelp"` -> `"PHELP"`).
pub fn canonical_pose_var(raw: &str) -> String {
    let up = raw.trim().to_ascii_uppercase();
    if let Some(rest) = up.strip_prefix('P')
        && !rest.is_empty()
        && rest.bytes().all(|b| b.is_ascii_digit())
        && let Ok(idx) = rest.parse::<u32>()
    {
        return format!("P{idx}");
    }
    up
}

/// Canonicalizes a joint variable identifier (`"j01"` -> `"J1"`).
pub fn canonical_joint_var(raw: &str) -> String {
    let up = raw.trim().to_ascii_uppercase();
    if let Some(rest) = up.strip_prefix('J')
        && !rest.is_empty()
        && rest.bytes().all(|b| b.is_ascii_digit())
        && let Ok(idx) = rest.parse::<u32>()
    {
        return format!("J{idx}");
    }
    up
}

/// Canonicalizes a numeric variable identifier (`"m01"` -> `"M1"`, `"iVar"` -> `"IVAR"`).
pub fn canonical_num_var(raw: &str) -> String {
    let up = raw.trim().to_ascii_uppercase();
    if let Some(rest) = up.strip_prefix('M')
        && !rest.is_empty()
        && rest.bytes().all(|b| b.is_ascii_digit())
        && let Ok(idx) = rest.parse::<u32>()
    {
        return format!("M{idx}");
    }
    up
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BinOp {
    Add,
    Sub,
    Mul,
    Div,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CmpOp {
    Eq,
    Ne,
    Lt,
    Le,
    Gt,
    Ge,
}

/// Scalar numeric expression supporting decimal/hex/binary constants, `M` variables, and `M_IN(bit)`.
#[derive(Debug, Clone, PartialEq)]
pub enum ScalarExpr {
    Number(f64),
    Var(String),
    DigitalIn(usize),
    Neg(Box<ScalarExpr>),
    Binary {
        op: BinOp,
        lhs: Box<ScalarExpr>,
        rhs: Box<ScalarExpr>,
    },
}

#[derive(Debug, Clone, PartialEq)]
pub struct Condition {
    pub op: CmpOp,
    pub lhs: ScalarExpr,
    pub rhs: ScalarExpr,
}

/// Cartesian pose expression in Z-up Base Frame `(mm, deg)`.
#[derive(Debug, Clone, PartialEq)]
pub enum PoseExpr {
    /// Named pose register (`P1`, `PHELP`, ...).
    Var(String),
    /// Readback of the robot's live Tool Center Point pose (`P_CURR`).
    CurrentPose,
    /// Inline pose constant `(X, Y, Z, A, B, C)` allowing scalar expressions per component.
    Literal(Box<[ScalarExpr; 6]>),
    /// Coordinate-wise offset in WORLD coordinates (`P1 + PHELP`).
    WorldAdd(Box<PoseExpr>, Box<PoseExpr>),
    /// Coordinate-wise difference in WORLD coordinates (`P1 - PHELP`).
    WorldSub(Box<PoseExpr>, Box<PoseExpr>),
    /// Homogeneous transform post-multiplication in local TOOL coordinates (`P1 * PHELP`).
    ToolMul(Box<PoseExpr>, Box<PoseExpr>),
}

/// Target for joint-interpolated `MOV` instructions.
#[derive(Debug, Clone, PartialEq)]
pub enum MovTarget {
    Pose(PoseExpr),
    JointVar(String),
}

/// Target for joint variable assignment `J1 = (...)` or `J1 = J_CURR`.
#[derive(Debug, Clone, PartialEq)]
pub enum JointAssignRhs {
    CurrentJoints,
    Degrees(Vec<ScalarExpr>),
}

/// Compiled statement with pre-resolved jump/loop instruction indices.
#[derive(Debug, Clone, PartialEq)]
pub enum Stmt {
    DefPos(Vec<String>),
    DefNum(Vec<String>),
    DefChar(Vec<String>),
    DefIo {
        alias: String,
        bit: usize,
    },
    AssignPose {
        name: String,
        expr: PoseExpr,
    },
    AssignJoint {
        name: String,
        rhs: JointAssignRhs,
    },
    AssignNum {
        name: String,
        expr: ScalarExpr,
    },
    AssignOut {
        bit: usize,
        expr: ScalarExpr,
    },
    Mov {
        target: MovTarget,
        tool_z_offset_mm: Option<ScalarExpr>,
    },
    Mvs {
        target: PoseExpr,
        tool_z_offset_mm: Option<ScalarExpr>,
    },
    Mvr {
        p1: PoseExpr,
        p2: PoseExpr,
        p3: PoseExpr,
    },
    Spd(ScalarExpr),
    Ovrd(ScalarExpr),
    Jovrd(ScalarExpr),
    Accel {
        accel_pct: ScalarExpr,
        decel_pct: Option<ScalarExpr>,
    },
    Cnt {
        enabled: ScalarExpr,
    },
    Torq {
        axis: ScalarExpr,
        percent: ScalarExpr,
    },
    Servo(bool),
    Dly(ScalarExpr),
    HOpen(usize),
    HClose(usize),
    Label(String),
    Goto {
        target_label: String,
        target_pc: usize,
    },
    Gosub {
        target_label: String,
        target_pc: usize,
    },
    Return,
    IfThen {
        cond: Condition,
        /// Jumps to `Else` + 1 if an `ELSE` branch exists, otherwise to `EndIf`.
        false_pc: usize,
    },
    Else {
        endif_pc: usize,
    },
    EndIf,
    For {
        var: String,
        start: ScalarExpr,
        end: ScalarExpr,
        step: ScalarExpr,
        /// PC immediately following the matching `NEXT` when the loop terminates on entry.
        after_next_pc: usize,
    },
    Next {
        var: Option<String>,
        for_pc: usize,
    },
    While {
        cond: Condition,
        after_wend_pc: usize,
    },
    Wend {
        while_pc: usize,
    },
    Wait {
        cond: Condition,
    },
    End,
}

/// Single executable instruction tied to its 1-based editor line number.
#[derive(Debug, Clone, PartialEq)]
pub struct Instruction {
    /// 1-based line number in the text editor for active/fault highlighting.
    pub source_line: usize,
    /// Optional explicit BASIC line number prefix (`10`, `20`, ...).
    pub basic_line_number: Option<u32>,
    pub stmt: Stmt,
}

/// Validated, jump-linked MELFA-BASIC V program ready for deterministic `FixedUpdate` execution.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Program {
    pub instructions: Vec<Instruction>,
}

impl Program {
    pub fn is_empty(&self) -> bool {
        self.instructions.is_empty()
    }
}
