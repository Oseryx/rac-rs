//! Line-mapped lexer and recursive-descent parser for MELFA-BASIC V robot scripts.

use std::collections::HashMap;

use thiserror::Error;

use crate::melfa::ast::{
    BinOp, CmpOp, Condition, Instruction, JointAssignRhs, MovTarget, PoseExpr, Program, ScalarExpr,
    Stmt, canonical_joint_var, canonical_num_var, canonical_pose_var,
};

/// Syntax or structural validation error referencing a 1-based editor line number.
#[derive(Debug, Clone, PartialEq, Eq, Error)]
#[error("Line {line}: {message}")]
pub struct ParseError {
    pub line: usize,
    pub message: String,
}

#[derive(Debug, Clone)]
enum UnlinkedStmt {
    Ready(Stmt),
    Goto(String),
    Gosub(String),
    IfBlock(Condition),
    IfInline { cond: Condition, body: Box<UnlinkedStmt> },
    Else,
    EndIf,
    For {
        var: String,
        start: ScalarExpr,
        end: ScalarExpr,
        step: ScalarExpr,
    },
    Next(Option<String>),
    While(Condition),
    Wend,
}

#[derive(Debug, Clone)]
struct RawInstruction {
    source_line: usize,
    basic_line_number: Option<u32>,
    stmt: UnlinkedStmt,
}

#[derive(Default)]
struct SymbolContext {
    pose_vars: HashMap<String, ()>,
    joint_vars: HashMap<String, ()>,
    num_vars: HashMap<String, ()>,
    char_vars: HashMap<String, ()>,
    io_aliases: HashMap<String, usize>,
}

impl SymbolContext {
    fn is_pose_ident(&self, raw: &str) -> bool {
        let up = raw.to_ascii_uppercase();
        if up == "P_CURR" {
            return true;
        }
        if self.pose_vars.contains_key(&up) {
            return true;
        }
        // Standard MELFA convention: P followed by digits or identifier (unless declared otherwise)
        up.starts_with('P')
            && up.len() > 1
            && !self.num_vars.contains_key(&up)
            && !self.char_vars.contains_key(&up)
            && !self.io_aliases.contains_key(&up)
    }

    fn is_joint_ident(&self, raw: &str) -> bool {
        let up = raw.to_ascii_uppercase();
        if up == "J_CURR" {
            return true;
        }
        if self.joint_vars.contains_key(&up) {
            return true;
        }
        up.starts_with('J')
            && up.len() > 1
            && up[1..].bytes().all(|b| b.is_ascii_digit())
            && !self.num_vars.contains_key(&up)
    }
}

/// Parses a multi-line MELFA-BASIC V source string into a jump-linked [`Program`].
pub fn parse_program(source: &str) -> Result<Program, ParseError> {
    let mut ctx = SymbolContext::default();
    let mut raw_insts: Vec<RawInstruction> = Vec::new();

    for (idx, raw_line) in source.lines().enumerate() {
        let line_no = idx + 1;
        let stripped = strip_comments(raw_line).trim();
        if stripped.is_empty() {
            continue;
        }

        let (basic_num, rest) = split_optional_line_number(stripped);
        let rest = rest.trim();
        if rest.is_empty() || is_rem_comment(rest) {
            continue;
        }

        let parsed = parse_statement(rest, line_no, &mut ctx)?;
        emit_unlinked(parsed, line_no, basic_num, &mut raw_insts);
    }

    link_program(raw_insts)
}

fn emit_unlinked(
    stmt: UnlinkedStmt,
    source_line: usize,
    basic_line_number: Option<u32>,
    out: &mut Vec<RawInstruction>,
) {
    match stmt {
        UnlinkedStmt::IfInline { cond, body } => {
            out.push(RawInstruction {
                source_line,
                basic_line_number,
                stmt: UnlinkedStmt::IfBlock(cond),
            });
            emit_unlinked(*body, source_line, None, out);
            out.push(RawInstruction {
                source_line,
                basic_line_number: None,
                stmt: UnlinkedStmt::EndIf,
            });
        }
        other => out.push(RawInstruction {
            source_line,
            basic_line_number,
            stmt: other,
        }),
    }
}

/// Strips `' ...` comments outside quoted strings.
fn strip_comments(line: &str) -> &str {
    let mut in_quotes = false;
    for (byte_idx, ch) in line.char_indices() {
        match ch {
            '"' => in_quotes = !in_quotes,
            '\'' if !in_quotes => return &line[..byte_idx],
            _ => {}
        }
    }
    line
}

fn is_rem_comment(s: &str) -> bool {
    if s.len() < 3 {
        return false;
    }
    if s[..3].eq_ignore_ascii_case("REM") {
        return s.len() == 3 || s.as_bytes()[3].is_ascii_whitespace();
    }
    false
}

fn split_optional_line_number(s: &str) -> (Option<u32>, &str) {
    let digits_len = s.bytes().take_while(|b| b.is_ascii_digit()).count();
    if digits_len == 0 {
        return (None, s);
    }
    let after = &s[digits_len..];
    if !after.is_empty() && !after.as_bytes()[0].is_ascii_whitespace() {
        return (None, s);
    }
    let num = s[..digits_len].parse::<u32>().ok();
    (num, after)
}

fn normalize_label(raw: &str, line: usize) -> Result<String, ParseError> {
    let trimmed = raw.trim();
    if let Some(stripped) = trimmed.strip_prefix('*') {
        let name = stripped.trim();
        if name.is_empty() || !is_valid_ident(name) {
            return Err(ParseError {
                line,
                message: format!("Invalid label '{trimmed}'; expected '*NAME'."),
            });
        }
        Ok(format!("*{}", name.to_ascii_uppercase()))
    } else if !trimmed.is_empty() && trimmed.bytes().all(|b| b.is_ascii_digit()) {
        // Classic numeric GOTO/GOSUB target (e.g. `GOTO 20`)
        let n = trimmed.parse::<u32>().map_err(|_| ParseError {
            line,
            message: format!("Invalid line target '{trimmed}'."),
        })?;
        Ok(format!("#{n}"))
    } else {
        Err(ParseError {
            line,
            message: format!("Jump target '{trimmed}' must start with '*' (e.g. '*LOOP') or be a line number."),
        })
    }
}

fn is_valid_ident(s: &str) -> bool {
    let mut chars = s.chars();
    let Some(first) = chars.next() else {
        return false;
    };
    if !(first.is_ascii_alphabetic() || first == '_') {
        return false;
    }
    chars.all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '$')
}

fn split_keyword_rest(s: &str) -> (&str, &str) {
    let s = s.trim();
    let kw_len = s
        .bytes()
        .take_while(|b| b.is_ascii_alphanumeric() || *b == b'_' || *b == b'$')
        .count();
    (&s[..kw_len], s[kw_len..].trim())
}

/// Splits top-level comma-separated arguments (ignoring commas nested inside parentheses or quotes).
fn split_top_level_commas(s: &str, line: usize) -> Result<Vec<&str>, ParseError> {
    let mut parts = Vec::new();
    let mut depth = 0i32;
    let mut in_quotes = false;
    let mut start = 0usize;

    for (idx, ch) in s.char_indices() {
        match ch {
            '"' => in_quotes = !in_quotes,
            '(' if !in_quotes => depth += 1,
            ')' if !in_quotes => {
                depth -= 1;
                if depth < 0 {
                    return Err(ParseError {
                        line,
                        message: "Unexpected closing parenthesis ')'.".into(),
                    });
                }
            }
            ',' if !in_quotes && depth == 0 => {
                parts.push(s[start..idx].trim());
                start = idx + 1;
            }
            _ => {}
        }
    }

    if in_quotes {
        return Err(ParseError {
            line,
            message: "Unterminated string literal.".into(),
        });
    }
    if depth != 0 {
        return Err(ParseError {
            line,
            message: "Unclosed parenthesis '('.".into(),
        });
    }

    parts.push(s[start..].trim());
    Ok(parts)
}

fn parse_statement(
    text: &str,
    line: usize,
    ctx: &mut SymbolContext,
) -> Result<UnlinkedStmt, ParseError> {
    let text = text.trim();

    // 1. Label definition: `*LOOP`
    if text.starts_with('*') {
        let label = normalize_label(text, line)?;
        return Ok(UnlinkedStmt::Ready(Stmt::Label(label)));
    }

    // 2. Check top-level assignment `LHS = RHS` before keyword dispatch (unless keyword starts with IF/FOR/WHILE/WAIT/DEF/ACT)
    let (kw, rest) = split_keyword_rest(text);
    let kw_up = kw.to_ascii_uppercase();

    match kw_up.as_str() {
        "DEF" => return parse_def(rest, line, ctx),
        "MOV" => return parse_mov(rest, line, ctx),
        "MVS" => return parse_mvs(rest, line, ctx),
        "MVR" => return parse_mvr(rest, line, ctx),
        "SPD" => {
            if rest.is_empty() {
                return Err(ParseError {
                    line,
                    message: "SPD requires a speed expression in mm/s (e.g. 'SPD 200').".into(),
                });
            }
            let expr = parse_scalar_expr(rest, line, ctx)?;
            return Ok(UnlinkedStmt::Ready(Stmt::Spd(expr)));
        }
        "OVRD" => {
            if rest.is_empty() {
                return Err(ParseError {
                    line,
                    message: "OVRD requires an override percentage 1..100 (e.g. 'OVRD 80').".into(),
                });
            }
            let expr = parse_scalar_expr(rest, line, ctx)?;
            return Ok(UnlinkedStmt::Ready(Stmt::Ovrd(expr)));
        }
        "JOVRD" => {
            if rest.is_empty() {
                return Err(ParseError {
                    line,
                    message: "JOVRD requires a joint override percentage 1..100 (e.g. 'JOVRD 50').".into(),
                });
            }
            let expr = parse_scalar_expr(rest, line, ctx)?;
            return Ok(UnlinkedStmt::Ready(Stmt::Jovrd(expr)));
        }
        "ACCEL" => {
            let args = split_top_level_commas(rest, line)?;
            if args.is_empty() || args[0].is_empty() {
                return Err(ParseError {
                    line,
                    message: "ACCEL requires 1 or 2 percentage arguments (e.g. 'ACCEL 50, 50').".into(),
                });
            }
            let accel_pct = parse_scalar_expr(args[0], line, ctx)?;
            let decel_pct = if args.len() >= 2 && !args[1].is_empty() {
                Some(parse_scalar_expr(args[1], line, ctx)?)
            } else {
                None
            };
            return Ok(UnlinkedStmt::Ready(Stmt::Accel {
                accel_pct,
                decel_pct,
            }));
        }
        "CNT" => {
            let args = split_top_level_commas(rest, line)?;
            if args.is_empty() || args[0].is_empty() {
                return Err(ParseError {
                    line,
                    message: "CNT requires mode 0 or 1 (e.g. 'CNT 0' or 'CNT 1, 100, 200').".into(),
                });
            }
            let enabled = parse_scalar_expr(args[0], line, ctx)?;
            return Ok(UnlinkedStmt::Ready(Stmt::Cnt { enabled }));
        }
        "TORQ" => {
            let args = split_top_level_commas(rest, line)?;
            if args.len() != 2 {
                return Err(ParseError {
                    line,
                    message: "TORQ requires axis number and torque % (e.g. 'TORQ 1, 40').".into(),
                });
            }
            let axis = parse_scalar_expr(args[0], line, ctx)?;
            let percent = parse_scalar_expr(args[1], line, ctx)?;
            return Ok(UnlinkedStmt::Ready(Stmt::Torq { axis, percent }));
        }
        "SERVO" => {
            let mode = rest.to_ascii_uppercase();
            return match mode.as_str() {
                "ON" | "1" => Ok(UnlinkedStmt::Ready(Stmt::Servo(true))),
                "OFF" | "0" => Ok(UnlinkedStmt::Ready(Stmt::Servo(false))),
                _ => Err(ParseError {
                    line,
                    message: format!("SERVO expects 'ON' or 'OFF', got '{rest}'."),
                }),
            };
        }
        "DLY" => {
            if rest.is_empty() {
                return Err(ParseError {
                    line,
                    message: "DLY requires a duration in seconds (e.g. 'DLY 0.5').".into(),
                });
            }
            let expr = parse_scalar_expr(rest, line, ctx)?;
            return Ok(UnlinkedStmt::Ready(Stmt::Dly(expr)));
        }
        "HOPEN" => {
            let hand = parse_hand_index(rest, line)?;
            return Ok(UnlinkedStmt::Ready(Stmt::HOpen(hand)));
        }
        "HCLOSE" => {
            let hand = parse_hand_index(rest, line)?;
            return Ok(UnlinkedStmt::Ready(Stmt::HClose(hand)));
        }
        "GOTO" => {
            let label = normalize_label(rest, line)?;
            return Ok(UnlinkedStmt::Goto(label));
        }
        "GOSUB" => {
            let label = normalize_label(rest, line)?;
            return Ok(UnlinkedStmt::Gosub(label));
        }
        "RETURN" => {
            return Ok(UnlinkedStmt::Ready(Stmt::Return));
        }
        "IF" => return parse_if(rest, line, ctx),
        "ELSE" => {
            if !rest.is_empty() {
                return Err(ParseError {
                    line,
                    message: format!("Unexpected tokens after ELSE: '{rest}'."),
                });
            }
            return Ok(UnlinkedStmt::Else);
        }
        "ENDIF" => {
            if !rest.is_empty() {
                return Err(ParseError {
                    line,
                    message: format!("Unexpected tokens after ENDIF: '{rest}'."),
                });
            }
            return Ok(UnlinkedStmt::EndIf);
        }
        "FOR" => return parse_for(rest, line, ctx),
        "NEXT" => {
            let var = if rest.is_empty() {
                None
            } else {
                if !is_valid_ident(rest) {
                    return Err(ParseError {
                        line,
                        message: format!("Invalid loop variable '{rest}' in NEXT."),
                    });
                }
                Some(canonical_num_var(rest))
            };
            return Ok(UnlinkedStmt::Next(var));
        }
        "WHILE" => {
            let cond = parse_condition(rest, line, ctx)?;
            return Ok(UnlinkedStmt::While(cond));
        }
        "WEND" => {
            if !rest.is_empty() {
                return Err(ParseError {
                    line,
                    message: format!("Unexpected tokens after WEND: '{rest}'."),
                });
            }
            return Ok(UnlinkedStmt::Wend);
        }
        "WAIT" => {
            let cond = parse_condition(rest, line, ctx)?;
            return Ok(UnlinkedStmt::Ready(Stmt::Wait { cond }));
        }
        "END" | "HLT" => {
            if rest.eq_ignore_ascii_case("IF") {
                return Ok(UnlinkedStmt::EndIf);
            }
            if !rest.is_empty() {
                return Err(ParseError {
                    line,
                    message: format!("Unexpected tokens after {kw_up}: '{rest}'."),
                });
            }
            return Ok(UnlinkedStmt::Ready(Stmt::End));
        }
        _ => {}
    }

    // 3. Variable / Pose / Joint / Digital Output assignment: `LHS = RHS`
    if let Some(eq_idx) = find_top_level_eq(text) {
        let lhs = text[..eq_idx].trim();
        let rhs = text[eq_idx + 1..].trim();
        return parse_assignment(lhs, rhs, line, ctx);
    }

    Err(ParseError {
        line,
        message: format!("Unrecognized MELFA-BASIC instruction '{kw}'."),
    })
}

fn find_top_level_eq(s: &str) -> Option<usize> {
    let mut depth = 0i32;
    let mut in_quotes = false;
    for (idx, ch) in s.char_indices() {
        match ch {
            '"' => in_quotes = !in_quotes,
            '(' if !in_quotes => depth += 1,
            ')' if !in_quotes => depth -= 1,
            '=' if !in_quotes && depth == 0 => return Some(idx),
            _ => {}
        }
    }
    None
}

fn parse_hand_index(rest: &str, line: usize) -> Result<usize, ParseError> {
    let trimmed = rest.trim();
    if trimmed.is_empty() {
        return Ok(1);
    }
    let idx = trimmed.parse::<usize>().map_err(|_| ParseError {
        line,
        message: format!("Invalid hand number '{trimmed}'; expected 1..8."),
    })?;
    if !(1..=8).contains(&idx) {
        return Err(ParseError {
            line,
            message: format!("Hand number {idx} out of range (expected 1..8)."),
        });
    }
    Ok(idx)
}

fn parse_def(rest: &str, line: usize, ctx: &mut SymbolContext) -> Result<UnlinkedStmt, ParseError> {
    let (kind, tail) = split_keyword_rest(rest);
    let kind_up = kind.to_ascii_uppercase();
    match kind_up.as_str() {
        "POS" => {
            let names = parse_ident_list(tail, line)?
                .into_iter()
                .map(|n| {
                    let c = canonical_pose_var(&n);
                    ctx.pose_vars.insert(c.clone(), ());
                    c
                })
                .collect();
            Ok(UnlinkedStmt::Ready(Stmt::DefPos(names)))
        }
        "JNT" => {
            for n in parse_ident_list(tail, line)? {
                ctx.joint_vars.insert(canonical_joint_var(&n), ());
            }
            Ok(UnlinkedStmt::Ready(Stmt::DefPos(Vec::new())))
        }
        "INTE" | "FLOAT" | "DOUBLE" => {
            let names = parse_ident_list(tail, line)?
                .into_iter()
                .map(|n| {
                    let c = canonical_num_var(&n);
                    ctx.num_vars.insert(c.clone(), ());
                    c
                })
                .collect();
            Ok(UnlinkedStmt::Ready(Stmt::DefNum(names)))
        }
        "CHAR" => {
            let names = parse_ident_list(tail, line)?
                .into_iter()
                .map(|n| {
                    let c = n.to_ascii_uppercase();
                    ctx.char_vars.insert(c.clone(), ());
                    c
                })
                .collect();
            Ok(UnlinkedStmt::Ready(Stmt::DefChar(names)))
        }
        "IO" => {
            // `DEF IO button = BIT, 3`
            let Some(eq_idx) = find_top_level_eq(tail) else {
                return Err(ParseError {
                    line,
                    message: "DEF IO syntax: 'DEF IO <name> = BIT, <channel>'.".into(),
                });
            };
            let alias = tail[..eq_idx].trim();
            if !is_valid_ident(alias) {
                return Err(ParseError {
                    line,
                    message: format!("Invalid IO alias '{alias}'."),
                });
            }
            let rhs_parts = split_top_level_commas(&tail[eq_idx + 1..], line)?;
            if rhs_parts.len() != 2 || !rhs_parts[0].eq_ignore_ascii_case("BIT") {
                return Err(ParseError {
                    line,
                    message: "DEF IO expects 'BIT, <channel>' on right-hand side.".into(),
                });
            }
            let bit = rhs_parts[1].parse::<usize>().map_err(|_| ParseError {
                line,
                message: format!("Invalid IO bit channel '{}'.", rhs_parts[1]),
            })?;
            if !(1..=16).contains(&bit) {
                return Err(ParseError {
                    line,
                    message: format!("IO channel {bit} out of supported range 1..16."),
                });
            }
            let alias_up = alias.to_ascii_uppercase();
            ctx.io_aliases.insert(alias_up.clone(), bit);
            Ok(UnlinkedStmt::Ready(Stmt::DefIo {
                alias: alias_up,
                bit,
            }))
        }
        _ => Err(ParseError {
            line,
            message: format!("Unsupported DEF type '{kind}'; expected POS, INTE, FLOAT, DOUBLE, CHAR, or IO."),
        }),
    }
}

fn parse_ident_list(s: &str, line: usize) -> Result<Vec<String>, ParseError> {
    let items = split_top_level_commas(s, line)?;
    if items.is_empty() || items[0].is_empty() {
        return Err(ParseError {
            line,
            message: "Expected at least one variable name after DEF.".into(),
        });
    }
    let mut out = Vec::with_capacity(items.len());
    for item in items {
        if !is_valid_ident(item) {
            return Err(ParseError {
                line,
                message: format!("Invalid identifier '{item}'."),
            });
        }
        out.push(item.to_string());
    }
    Ok(out)
}

fn parse_assignment(
    lhs: &str,
    rhs: &str,
    line: usize,
    ctx: &mut SymbolContext,
) -> Result<UnlinkedStmt, ParseError> {
    if rhs.is_empty() {
        return Err(ParseError {
            line,
            message: format!("Missing right-hand expression in assignment to '{lhs}'."),
        });
    }

    // 1. `M_OUT(bit) = expr`
    let lhs_up = lhs.to_ascii_uppercase();
    if let Some(inner) = lhs_up
        .strip_prefix("M_OUT(")
        .and_then(|s| s.strip_suffix(')'))
    {
        let bit = inner.trim().parse::<usize>().map_err(|_| ParseError {
            line,
            message: format!("Invalid M_OUT bit index '{inner}'."),
        })?;
        if !(1..=16).contains(&bit) {
            return Err(ParseError {
                line,
                message: format!("M_OUT({bit}) out of supported range 1..16."),
            });
        }
        let expr = parse_scalar_expr(rhs, line, ctx)?;
        return Ok(UnlinkedStmt::Ready(Stmt::AssignOut { bit, expr }));
    }

    if !is_valid_ident(lhs) {
        return Err(ParseError {
            line,
            message: format!("Invalid assignment target '{lhs}'."),
        });
    }

    // 2. Declared IO alias (`lamp = 1`)
    if let Some(&bit) = ctx.io_aliases.get(&lhs_up) {
        let expr = parse_scalar_expr(rhs, line, ctx)?;
        return Ok(UnlinkedStmt::Ready(Stmt::AssignOut { bit, expr }));
    }

    // 3. String variable (`C1$ = "text"` or `DEF CHAR cVar`)
    if lhs_up.ends_with('$') || ctx.char_vars.contains_key(&lhs_up) {
        return Ok(UnlinkedStmt::Ready(Stmt::DefChar(Vec::new())));
    }

    // 4. Joint variable (`J1 = (0, -30, 90, 0, 60, 0)` or `J1 = J_CURR`)
    if ctx.is_joint_ident(lhs) {
        let jname = canonical_joint_var(lhs);
        ctx.joint_vars.insert(jname.clone(), ());
        if rhs.eq_ignore_ascii_case("J_CURR") {
            return Ok(UnlinkedStmt::Ready(Stmt::AssignJoint {
                name: jname,
                rhs: JointAssignRhs::CurrentJoints,
            }));
        }
        let inner = strip_enclosing_parens(rhs).ok_or_else(|| ParseError {
            line,
            message: format!("Joint assignment '{lhs} = ...' expects '(j1, j2, ...)' or 'J_CURR'."),
        })?;
        let items = split_top_level_commas(inner, line)?;
        if items.is_empty() || items[0].is_empty() {
            return Err(ParseError {
                line,
                message: "Joint tuple cannot be empty.".into(),
            });
        }
        let mut exprs = Vec::with_capacity(items.len());
        for it in items {
            exprs.push(parse_scalar_expr(it, line, ctx)?);
        }
        return Ok(UnlinkedStmt::Ready(Stmt::AssignJoint {
            name: jname,
            rhs: JointAssignRhs::Degrees(exprs),
        }));
    }

    // 5. Pose variable (`P1 = (X, Y, Z, A, B, C)`, `P1 = P_CURR`, `P2 = P1 + PHELP`)
    if ctx.is_pose_ident(lhs) {
        if lhs_up == "P_CURR" {
            return Err(ParseError {
                line,
                message: "P_CURR is a read-only current pose register and cannot be assigned.".into(),
            });
        }
        let pname = canonical_pose_var(lhs);
        ctx.pose_vars.insert(pname.clone(), ());
        let expr = parse_pose_expr(rhs, line, ctx)?;
        return Ok(UnlinkedStmt::Ready(Stmt::AssignPose { name: pname, expr }));
    }

    // 6. Numeric variable (`M1 = 1`, `iVar = iVar + 1`)
    let nname = canonical_num_var(lhs);
    ctx.num_vars.insert(nname.clone(), ());
    let expr = parse_scalar_expr(rhs, line, ctx)?;
    Ok(UnlinkedStmt::Ready(Stmt::AssignNum { name: nname, expr }))
}

fn parse_mov(rest: &str, line: usize, ctx: &SymbolContext) -> Result<UnlinkedStmt, ParseError> {
    let args = split_top_level_commas(rest, line)?;
    if args.is_empty() || args[0].is_empty() {
        return Err(ParseError {
            line,
            message: "MOV requires a target pose or joint variable (e.g. 'MOV P1' or 'MOV P1, -40').".into(),
        });
    }
    if args.len() > 2 {
        return Err(ParseError {
            line,
            message: "MOV accepts at most 2 arguments: '<target> [, <tool_z_offset_mm>]'.".into(),
        });
    }

    let first = args[0];
    let target = if is_valid_ident(first) && ctx.is_joint_ident(first) {
        MovTarget::JointVar(canonical_joint_var(first))
    } else {
        MovTarget::Pose(parse_pose_expr(first, line, ctx)?)
    };

    let tool_z_offset_mm = if args.len() == 2 {
        Some(parse_scalar_expr(args[1], line, ctx)?)
    } else {
        None
    };

    Ok(UnlinkedStmt::Ready(Stmt::Mov {
        target,
        tool_z_offset_mm,
    }))
}

fn parse_mvs(rest: &str, line: usize, ctx: &SymbolContext) -> Result<UnlinkedStmt, ParseError> {
    let args = split_top_level_commas(rest, line)?;
    if args.is_empty() || args[0].is_empty() {
        return Err(ParseError {
            line,
            message: "MVS requires a target pose (e.g. 'MVS P1' or 'MVS P1, -40').".into(),
        });
    }
    if args.len() > 2 {
        return Err(ParseError {
            line,
            message: "MVS accepts at most 2 arguments: '<pose> [, <tool_z_offset_mm>]'.".into(),
        });
    }

    let target = parse_pose_expr(args[0], line, ctx)?;
    let tool_z_offset_mm = if args.len() == 2 {
        Some(parse_scalar_expr(args[1], line, ctx)?)
    } else {
        None
    };

    Ok(UnlinkedStmt::Ready(Stmt::Mvs {
        target,
        tool_z_offset_mm,
    }))
}

fn parse_mvr(rest: &str, line: usize, ctx: &SymbolContext) -> Result<UnlinkedStmt, ParseError> {
    let args = split_top_level_commas(rest, line)?;
    if args.len() != 3 {
        return Err(ParseError {
            line,
            message: "MVR requires 3 poses (start, transit, end): 'MVR P1, P2, P3'.".into(),
        });
    }
    let p1 = parse_pose_expr(args[0], line, ctx)?;
    let p2 = parse_pose_expr(args[1], line, ctx)?;
    let p3 = parse_pose_expr(args[2], line, ctx)?;
    Ok(UnlinkedStmt::Ready(Stmt::Mvr { p1, p2, p3 }))
}

fn parse_if(rest: &str, line: usize, ctx: &mut SymbolContext) -> Result<UnlinkedStmt, ParseError> {
    let Some((cond_str, after_then)) = split_case_insensitive_word(rest, "THEN") else {
        return Err(ParseError {
            line,
            message: "IF statement is missing 'THEN' (e.g. 'IF M1 = 1 THEN').".into(),
        });
    };
    let cond = parse_condition(cond_str, line, ctx)?;
    let after_then = after_then.trim();
    if after_then.is_empty() {
        Ok(UnlinkedStmt::IfBlock(cond))
    } else {
        let inline_body = parse_statement(after_then, line, ctx)?;
        Ok(UnlinkedStmt::IfInline {
            cond,
            body: Box::new(inline_body),
        })
    }
}

fn parse_for(rest: &str, line: usize, ctx: &mut SymbolContext) -> Result<UnlinkedStmt, ParseError> {
    let Some(eq_idx) = find_top_level_eq(rest) else {
        return Err(ParseError {
            line,
            message: "FOR syntax: 'FOR <var> = <start> TO <end> [STEP <step>]'.".into(),
        });
    };
    let var_raw = rest[..eq_idx].trim();
    if !is_valid_ident(var_raw) {
        return Err(ParseError {
            line,
            message: format!("Invalid FOR loop variable '{var_raw}'."),
        });
    }
    let var = canonical_num_var(var_raw);
    ctx.num_vars.insert(var.clone(), ());

    let rhs = rest[eq_idx + 1..].trim();
    let Some((start_str, after_to)) = split_case_insensitive_word(rhs, "TO") else {
        return Err(ParseError {
            line,
            message: "FOR statement is missing 'TO' (e.g. 'FOR M1 = 1 TO 5').".into(),
        });
    };

    let (end_str, step_expr) =
        if let Some((e_str, s_str)) = split_case_insensitive_word(after_to, "STEP") {
            (e_str, parse_scalar_expr(s_str, line, ctx)?)
        } else {
            (after_to, ScalarExpr::Number(1.0))
        };

    let start = parse_scalar_expr(start_str, line, ctx)?;
    let end = parse_scalar_expr(end_str, line, ctx)?;

    Ok(UnlinkedStmt::For {
        var,
        start,
        end,
        step: step_expr,
    })
}

/// Splits `s` at a top-level standalone keyword `word` (outside parentheses/quotes).
fn split_case_insensitive_word<'a>(s: &'a str, word: &str) -> Option<(&'a str, &'a str)> {
    let bytes = s.as_bytes();
    let wlen = word.len();
    if bytes.len() < wlen {
        return None;
    }

    let mut depth = 0i32;
    let mut in_quotes = false;
    for idx in 0..=(bytes.len() - wlen) {
        let b = bytes[idx];
        match b {
            b'"' => in_quotes = !in_quotes,
            b'(' if !in_quotes => depth += 1,
            b')' if !in_quotes => depth -= 1,
            _ => {}
        }
        if !in_quotes && depth == 0 && s.is_char_boundary(idx) && s.is_char_boundary(idx + wlen) {
            let prev_ok = idx == 0 || !is_ident_byte(bytes[idx - 1]);
            let next_ok = idx + wlen == bytes.len() || !is_ident_byte(bytes[idx + wlen]);
            if prev_ok && next_ok && s[idx..idx + wlen].eq_ignore_ascii_case(word) {
                return Some((s[..idx].trim(), s[idx + wlen..].trim()));
            }
        }
    }
    None
}

fn is_ident_byte(b: u8) -> bool {
    b.is_ascii_alphanumeric() || b == b'_' || b == b'$'
}

fn strip_enclosing_parens(s: &str) -> Option<&str> {
    let s = s.trim();
    if !(s.starts_with('(') && s.ends_with(')')) {
        return None;
    }
    let mut depth = 0i32;
    for (idx, ch) in s.char_indices() {
        match ch {
            '(' => depth += 1,
            ')' => {
                depth -= 1;
                if depth == 0 && idx + 1 < s.len() {
                    return None;
                }
            }
            _ => {}
        }
    }
    (depth == 0).then(|| s[1..s.len() - 1].trim())
}

// ============================================================================
// Pose Expression Parser (`P1`, `P_CURR`, `(x,y,z,a,b,c)`, `+`, `-`, `*`)
// ============================================================================

fn parse_pose_expr(s: &str, line: usize, ctx: &SymbolContext) -> Result<PoseExpr, ParseError> {
    let s = s.trim();
    if s.is_empty() {
        return Err(ParseError {
            line,
            message: "Expected a pose expression (e.g. 'P1', 'P_CURR', or '(X, Y, Z, A, B, C)').".into(),
        });
    }

    // Precedence: `+` / `-` (WORLD offset) lower than `*` (TOOL offset), left-associative.
    if let Some((lhs_s, op, rhs_s)) = rsplit_top_level_pose_add_sub(s) {
        let lhs = parse_pose_expr(lhs_s, line, ctx)?;
        let rhs = parse_pose_expr(rhs_s, line, ctx)?;
        return Ok(match op {
            '+' => PoseExpr::WorldAdd(Box::new(lhs), Box::new(rhs)),
            _ => PoseExpr::WorldSub(Box::new(lhs), Box::new(rhs)),
        });
    }

    if let Some((lhs_s, rhs_s)) = rsplit_top_level_char(s, '*') {
        let lhs = parse_pose_expr(lhs_s, line, ctx)?;
        let rhs = parse_pose_expr(rhs_s, line, ctx)?;
        return Ok(PoseExpr::ToolMul(Box::new(lhs), Box::new(rhs)));
    }

    if let Some(inner) = strip_enclosing_parens(s) {
        let items = split_top_level_commas(inner, line)?;
        if items.len() == 6 {
            let coords = [
                parse_scalar_expr(items[0], line, ctx)?,
                parse_scalar_expr(items[1], line, ctx)?,
                parse_scalar_expr(items[2], line, ctx)?,
                parse_scalar_expr(items[3], line, ctx)?,
                parse_scalar_expr(items[4], line, ctx)?,
                parse_scalar_expr(items[5], line, ctx)?,
            ];
            return Ok(PoseExpr::Literal(Box::new(coords)));
        } else if items.len() == 1 {
            return parse_pose_expr(inner, line, ctx);
        } else {
            return Err(ParseError {
                line,
                message: format!(
                    "Pose constant must have 6 components (X, Y, Z, A, B, C), found {}.",
                    items.len()
                ),
            });
        }
    }

    if s.eq_ignore_ascii_case("P_CURR") {
        return Ok(PoseExpr::CurrentPose);
    }

    if is_valid_ident(s) && ctx.is_pose_ident(s) {
        return Ok(PoseExpr::Var(canonical_pose_var(s)));
    }

    Err(ParseError {
        line,
        message: format!(
            "Invalid pose expression '{s}'; expected pose variable (e.g. 'P1'), 'P_CURR', or '(X, Y, Z, A, B, C)'."
        ),
    })
}

fn rsplit_top_level_pose_add_sub(s: &str) -> Option<(&str, char, &str)> {
    let mut depth = 0i32;
    let chars: Vec<(usize, char)> = s.char_indices().collect();
    for i in (0..chars.len()).rev() {
        let (byte_idx, ch) = chars[i];
        match ch {
            ')' => depth += 1,
            '(' => depth -= 1,
            '+' | '-' if depth == 0 && i > 0 => {
                // Ensure this is binary +/- rather than unary sign after another operator
                let prev_non_ws = s[..byte_idx].chars().rev().find(|c| !c.is_whitespace());
                if let Some(prev) = prev_non_ws
                    && prev != '+'
                    && prev != '-'
                    && prev != '*'
                    && prev != '/'
                {
                    return Some((s[..byte_idx].trim(), ch, s[byte_idx + 1..].trim()));
                }
            }
            _ => {}
        }
    }
    None
}

fn rsplit_top_level_char(s: &str, target: char) -> Option<(&str, &str)> {
    let mut depth = 0i32;
    let chars: Vec<(usize, char)> = s.char_indices().collect();
    for i in (0..chars.len()).rev() {
        let (byte_idx, ch) = chars[i];
        match ch {
            ')' => depth += 1,
            '(' => depth -= 1,
            c if c == target && depth == 0 && i > 0 => {
                return Some((s[..byte_idx].trim(), s[byte_idx + 1..].trim()));
            }
            _ => {}
        }
    }
    None
}

// ============================================================================
// Condition & Scalar Expression Parser
// ============================================================================

fn parse_condition(s: &str, line: usize, ctx: &SymbolContext) -> Result<Condition, ParseError> {
    let mut depth = 0i32;
    let bytes = s.as_bytes();
    let mut i = 0usize;

    while i < bytes.len() {
        match bytes[i] {
            b'(' => depth += 1,
            b')' => depth -= 1,
            _ if depth == 0 => {
                let two = if i + 1 < bytes.len() {
                    std::str::from_utf8(&bytes[i..i + 2]).ok()
                } else {
                    None
                };
                if let Some(op2) = two {
                    let cmp = match op2 {
                        "<>" | "!=" => Some(CmpOp::Ne),
                        "<=" => Some(CmpOp::Le),
                        ">=" => Some(CmpOp::Ge),
                        "==" => Some(CmpOp::Eq),
                        _ => None,
                    };
                    if let Some(op) = cmp {
                        let lhs = parse_scalar_expr(s[..i].trim(), line, ctx)?;
                        let rhs = parse_scalar_expr(s[i + 2..].trim(), line, ctx)?;
                        return Ok(Condition { op, lhs, rhs });
                    }
                }
                let single = match bytes[i] {
                    b'=' => Some(CmpOp::Eq),
                    b'<' => Some(CmpOp::Lt),
                    b'>' => Some(CmpOp::Gt),
                    _ => None,
                };
                if let Some(op) = single {
                    let lhs = parse_scalar_expr(s[..i].trim(), line, ctx)?;
                    let rhs = parse_scalar_expr(s[i + 1..].trim(), line, ctx)?;
                    return Ok(Condition { op, lhs, rhs });
                }
            }
            _ => {}
        }
        i += 1;
    }

    Err(ParseError {
        line,
        message: format!("Expected comparison operator (=, <>, <, <=, >, >=) in condition '{s}'."),
    })
}

fn parse_scalar_expr(s: &str, line: usize, ctx: &SymbolContext) -> Result<ScalarExpr, ParseError> {
    let tokens = tokenize_scalar(s, line)?;
    let mut pos = 0usize;
    let expr = parse_add_sub(&tokens, &mut pos, line, ctx)?;
    if pos < tokens.len() {
        return Err(ParseError {
            line,
            message: format!("Unexpected token '{:?}' in expression '{s}'.", tokens[pos]),
        });
    }
    Ok(expr)
}

#[derive(Debug, Clone, PartialEq)]
enum ScalarTok {
    Num(f64),
    Ident(String),
    LParen,
    RParen,
    Plus,
    Minus,
    Star,
    Slash,
}

fn tokenize_scalar(s: &str, line: usize) -> Result<Vec<ScalarTok>, ParseError> {
    let mut out = Vec::new();
    let bytes = s.as_bytes();
    let mut i = 0usize;

    while i < bytes.len() {
        let b = bytes[i];
        if b.is_ascii_whitespace() {
            i += 1;
            continue;
        }
        match b {
            b'(' => {
                out.push(ScalarTok::LParen);
                i += 1;
            }
            b')' => {
                out.push(ScalarTok::RParen);
                i += 1;
            }
            b'+' => {
                out.push(ScalarTok::Plus);
                i += 1;
            }
            b'-' => {
                out.push(ScalarTok::Minus);
                i += 1;
            }
            b'*' => {
                out.push(ScalarTok::Star);
                i += 1;
            }
            b'/' => {
                out.push(ScalarTok::Slash);
                i += 1;
            }
            b'&' => {
                // MELFA-BASIC hexadecimal `&H0F1A` or binary `&B00101101` constants (Handbook p. 10)
                if i + 2 > bytes.len() {
                    return Err(ParseError {
                        line,
                        message: "Incomplete '&H' or '&B' numeric constant.".into(),
                    });
                }
                let radix = match bytes[i + 1] {
                    b'H' | b'h' => 16,
                    b'B' | b'b' => 2,
                    other => {
                        return Err(ParseError {
                            line,
                            message: format!(
                                "Unknown constant prefix '&{}'; expected '&H' or '&B'.",
                                other as char
                            ),
                        });
                    }
                };
                i += 2;
                let start = i;
                while i < bytes.len() && bytes[i].is_ascii_hexdigit() {
                    i += 1;
                }
                let digits = &s[start..i];
                let val = i64::from_str_radix(digits, radix).map_err(|_| ParseError {
                    line,
                    message: format!("Invalid base-{radix} integer literal '{digits}'."),
                })?;
                out.push(ScalarTok::Num(val as f64));
            }
            b'0'..=b'9' | b'.' => {
                let start = i;
                while i < bytes.len() && (bytes[i].is_ascii_digit() || bytes[i] == b'.') {
                    i += 1;
                }
                if i < bytes.len() && (bytes[i] == b'e' || bytes[i] == b'E') {
                    i += 1;
                    if i < bytes.len() && (bytes[i] == b'+' || bytes[i] == b'-') {
                        i += 1;
                    }
                    while i < bytes.len() && bytes[i].is_ascii_digit() {
                        i += 1;
                    }
                }
                let num_str = &s[start..i];
                let val = num_str.parse::<f64>().map_err(|_| ParseError {
                    line,
                    message: format!("Invalid number '{num_str}'."),
                })?;
                out.push(ScalarTok::Num(val));
            }
            _ if b.is_ascii_alphabetic() || b == b'_' => {
                let start = i;
                while i < bytes.len() && is_ident_byte(bytes[i]) {
                    i += 1;
                }
                out.push(ScalarTok::Ident(s[start..i].to_string()));
            }
            _ => {
                return Err(ParseError {
                    line,
                    message: format!("Unexpected character '{}' in numeric expression '{s}'.", b as char),
                });
            }
        }
    }

    if out.is_empty() {
        return Err(ParseError {
            line,
            message: "Expected numeric expression.".into(),
        });
    }
    Ok(out)
}

fn parse_add_sub(
    toks: &[ScalarTok],
    pos: &mut usize,
    line: usize,
    ctx: &SymbolContext,
) -> Result<ScalarExpr, ParseError> {
    let mut node = parse_mul_div(toks, pos, line, ctx)?;
    while let Some(tok) = toks.get(*pos) {
        let op = match tok {
            ScalarTok::Plus => BinOp::Add,
            ScalarTok::Minus => BinOp::Sub,
            _ => break,
        };
        *pos += 1;
        let rhs = parse_mul_div(toks, pos, line, ctx)?;
        node = ScalarExpr::Binary {
            op,
            lhs: Box::new(node),
            rhs: Box::new(rhs),
        };
    }
    Ok(node)
}

fn parse_mul_div(
    toks: &[ScalarTok],
    pos: &mut usize,
    line: usize,
    ctx: &SymbolContext,
) -> Result<ScalarExpr, ParseError> {
    let mut node = parse_unary(toks, pos, line, ctx)?;
    while let Some(tok) = toks.get(*pos) {
        let op = match tok {
            ScalarTok::Star => BinOp::Mul,
            ScalarTok::Slash => BinOp::Div,
            _ => break,
        };
        *pos += 1;
        let rhs = parse_unary(toks, pos, line, ctx)?;
        node = ScalarExpr::Binary {
            op,
            lhs: Box::new(node),
            rhs: Box::new(rhs),
        };
    }
    Ok(node)
}

fn parse_unary(
    toks: &[ScalarTok],
    pos: &mut usize,
    line: usize,
    ctx: &SymbolContext,
) -> Result<ScalarExpr, ParseError> {
    match toks.get(*pos) {
        Some(ScalarTok::Plus) => {
            *pos += 1;
            parse_unary(toks, pos, line, ctx)
        }
        Some(ScalarTok::Minus) => {
            *pos += 1;
            let inner = parse_unary(toks, pos, line, ctx)?;
            Ok(ScalarExpr::Neg(Box::new(inner)))
        }
        _ => parse_primary(toks, pos, line, ctx),
    }
}

fn parse_primary(
    toks: &[ScalarTok],
    pos: &mut usize,
    line: usize,
    ctx: &SymbolContext,
) -> Result<ScalarExpr, ParseError> {
    let Some(tok) = toks.get(*pos) else {
        return Err(ParseError {
            line,
            message: "Unexpected end of numeric expression.".into(),
        });
    };

    match tok {
        ScalarTok::Num(v) => {
            *pos += 1;
            Ok(ScalarExpr::Number(*v))
        }
        ScalarTok::LParen => {
            *pos += 1;
            let expr = parse_add_sub(toks, pos, line, ctx)?;
            if toks.get(*pos) != Some(&ScalarTok::RParen) {
                return Err(ParseError {
                    line,
                    message: "Missing closing ')' in numeric expression.".into(),
                });
            }
            *pos += 1;
            Ok(expr)
        }
        ScalarTok::Ident(ident) => {
            *pos += 1;
            let up = ident.to_ascii_uppercase();
            if up == "M_IN" {
                if toks.get(*pos) != Some(&ScalarTok::LParen) {
                    return Err(ParseError {
                        line,
                        message: "M_IN requires a bit channel in parentheses, e.g. 'M_IN(1)'.".into(),
                    });
                }
                *pos += 1;
                let Some(ScalarTok::Num(bit_f)) = toks.get(*pos) else {
                    return Err(ParseError {
                        line,
                        message: "M_IN(<bit>) requires an integer channel 1..16.".into(),
                    });
                };
                let bit = *bit_f as usize;
                if !(1..=16).contains(&bit) {
                    return Err(ParseError {
                        line,
                        message: format!("M_IN({bit}) out of supported range 1..16."),
                    });
                }
                *pos += 1;
                if toks.get(*pos) != Some(&ScalarTok::RParen) {
                    return Err(ParseError {
                        line,
                        message: "Missing closing ')' after M_IN(<bit>).".into(),
                    });
                }
                *pos += 1;
                return Ok(ScalarExpr::DigitalIn(bit));
            }

            if let Some(&bit) = ctx.io_aliases.get(&up) {
                return Ok(ScalarExpr::DigitalIn(bit));
            }

            Ok(ScalarExpr::Var(canonical_num_var(ident)))
        }
        other => Err(ParseError {
            line,
            message: format!("Unexpected token '{other:?}' in numeric expression."),
        }),
    }
}

// ============================================================================
// Jump & Structured Block Linker
// ============================================================================

struct OpenIf {
    if_pc: usize,
    else_pc: Option<usize>,
    line: usize,
}

struct OpenFor {
    for_pc: usize,
    var: String,
    line: usize,
}

struct OpenWhile {
    while_pc: usize,
    line: usize,
}

fn link_program(raw: Vec<RawInstruction>) -> Result<Program, ParseError> {
    let mut labels: HashMap<String, usize> = HashMap::new();
    for (pc, inst) in raw.iter().enumerate() {
        if let Some(num) = inst.basic_line_number {
            let key = format!("#{num}");
            labels.entry(key).or_insert(pc);
        }
        if let UnlinkedStmt::Ready(Stmt::Label(lbl)) = &inst.stmt
            && labels.insert(lbl.clone(), pc).is_some()
        {
            return Err(ParseError {
                line: inst.source_line,
                message: format!("Duplicate label '{lbl}'."),
            });
        }
    }

    let mut instructions: Vec<Instruction> = Vec::with_capacity(raw.len());
    let mut if_stack: Vec<OpenIf> = Vec::new();
    let mut for_stack: Vec<OpenFor> = Vec::new();
    let mut while_stack: Vec<OpenWhile> = Vec::new();

    for (pc, item) in raw.into_iter().enumerate() {
        let line = item.source_line;
        let basic_line_number = item.basic_line_number;

        let stmt = match item.stmt {
            UnlinkedStmt::Ready(s) => s,
            UnlinkedStmt::Goto(target_label) => {
                let Some(&target_pc) = labels.get(&target_label) else {
                    return Err(ParseError {
                        line,
                        message: format!("Unknown GOTO target '{target_label}'."),
                    });
                };
                Stmt::Goto {
                    target_label,
                    target_pc,
                }
            }
            UnlinkedStmt::Gosub(target_label) => {
                let Some(&target_pc) = labels.get(&target_label) else {
                    return Err(ParseError {
                        line,
                        message: format!("Unknown GOSUB target '{target_label}'."),
                    });
                };
                Stmt::Gosub {
                    target_label,
                    target_pc,
                }
            }
            UnlinkedStmt::IfBlock(cond) => {
                if_stack.push(OpenIf {
                    if_pc: pc,
                    else_pc: None,
                    line,
                });
                Stmt::IfThen { cond, false_pc: 0 }
            }
            UnlinkedStmt::Else => {
                let Some(top) = if_stack.last_mut() else {
                    return Err(ParseError {
                        line,
                        message: "ELSE without matching IF.".into(),
                    });
                };
                if top.else_pc.is_some() {
                    return Err(ParseError {
                        line,
                        message: "Multiple ELSE branches inside the same IF block.".into(),
                    });
                }
                top.else_pc = Some(pc);
                Stmt::Else { endif_pc: 0 }
            }
            UnlinkedStmt::EndIf => {
                let Some(open_if) = if_stack.pop() else {
                    return Err(ParseError {
                        line,
                        message: "ENDIF without matching IF.".into(),
                    });
                };
                let false_target = open_if.else_pc.map(|epc| epc + 1).unwrap_or(pc);
                if let Stmt::IfThen { false_pc, .. } = &mut instructions[open_if.if_pc].stmt {
                    *false_pc = false_target;
                }
                if let Some(epc) = open_if.else_pc
                    && let Stmt::Else { endif_pc } = &mut instructions[epc].stmt
                {
                    *endif_pc = pc;
                }
                Stmt::EndIf
            }
            UnlinkedStmt::For {
                var,
                start,
                end,
                step,
            } => {
                for_stack.push(OpenFor {
                    for_pc: pc,
                    var: var.clone(),
                    line,
                });
                Stmt::For {
                    var,
                    start,
                    end,
                    step,
                    after_next_pc: 0,
                }
            }
            UnlinkedStmt::Next(opt_var) => {
                let Some(open_for) = for_stack.pop() else {
                    return Err(ParseError {
                        line,
                        message: "NEXT without matching FOR.".into(),
                    });
                };
                if let Some(ref v) = opt_var
                    && v != &open_for.var
                {
                    return Err(ParseError {
                        line,
                        message: format!(
                            "NEXT variable '{v}' does not match open FOR '{}' (started on line {}).",
                            open_for.var, open_for.line
                        ),
                    });
                }
                if let Stmt::For { after_next_pc, .. } = &mut instructions[open_for.for_pc].stmt {
                    *after_next_pc = pc + 1;
                }
                Stmt::Next {
                    var: opt_var,
                    for_pc: open_for.for_pc,
                }
            }
            UnlinkedStmt::While(cond) => {
                while_stack.push(OpenWhile {
                    while_pc: pc,
                    line,
                });
                Stmt::While {
                    cond,
                    after_wend_pc: 0,
                }
            }
            UnlinkedStmt::Wend => {
                let Some(open_w) = while_stack.pop() else {
                    return Err(ParseError {
                        line,
                        message: "WEND without matching WHILE.".into(),
                    });
                };
                if let Stmt::While { after_wend_pc, .. } = &mut instructions[open_w.while_pc].stmt {
                    *after_wend_pc = pc + 1;
                }
                Stmt::Wend {
                    while_pc: open_w.while_pc,
                }
            }
            UnlinkedStmt::IfInline { .. } => unreachable!("desugared prior to linking"),
        };

        instructions.push(Instruction {
            source_line: line,
            basic_line_number,
            stmt,
        });
    }

    if let Some(unclosed) = for_stack.last() {
        return Err(ParseError {
            line: unclosed.line,
            message: format!("Unclosed FOR '{}' loop (missing NEXT).", unclosed.var),
        });
    }
    if let Some(unclosed) = if_stack.last() {
        return Err(ParseError {
            line: unclosed.line,
            message: "Unclosed IF block (missing ENDIF).".into(),
        });
    }
    if let Some(unclosed) = while_stack.last() {
        return Err(ParseError {
            line: unclosed.line,
            message: "Unclosed WHILE loop (missing WEND).".into(),
        });
    }

    Ok(Program { instructions })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_numbered_and_unnumbered_handbook_programs_with_pose_algebra() {
        let src = r#"
            ' MELFA-BASIC V Handbook sample
            10 SERVO ON
            20 OVRD 80
            30 JOVRD 50
            40 SPD 250
            DEF POS PHELP
            P1 = (420.0, -80.0, 310.0, 180.0, 0.0, -90.0) ' Pick pose
            PHELP = (0, 0, 40, 0, 0, 0)
            P2 = P_CURR
            *CYCLE
            FOR M01 = 1 TO 3 STEP 1
                MOV P1, -50          ' Approach 50 mm back along TOOL-Z
                MVS P1               ' Plunge linearly
                HCLOSE 1
                DLY 0.25
                MVS P1 + PHELP       ' Lift in WORLD +Z
                MOV P1 * (0, 0, -40, 0, 0, 0) ' Offset in TOOL
                HOPEN 1
            NEXT M1
            IF M_IN(1) = 1 THEN
                GOTO *CYCLE
            ELSE
                M_OUT(1) = 1
            ENDIF
            END
        "#;

        let prog = parse_program(src).expect("valid handbook program must parse");
        assert!(!prog.instructions.is_empty());

        // Verify label target and FOR/NEXT cross-linking
        let label_pc = prog
            .instructions
            .iter()
            .position(|i| matches!(&i.stmt, Stmt::Label(l) if l == "*CYCLE"))
            .expect("*CYCLE must exist");
        let goto_ok = prog.instructions.iter().any(
            |i| matches!(&i.stmt, Stmt::Goto { target_pc, .. } if *target_pc == label_pc),
        );
        assert!(goto_ok, "GOTO *CYCLE must point to *CYCLE pc");

        let for_pc = prog
            .instructions
            .iter()
            .position(|i| matches!(&i.stmt, Stmt::For { var, .. } if var == "M1"))
            .expect("FOR M1 must exist");
        let next_pc = prog
            .instructions
            .iter()
            .position(|i| matches!(&i.stmt, Stmt::Next { for_pc: f, .. } if *f == for_pc))
            .expect("NEXT M1 must link back to FOR M1");
        if let Stmt::For { after_next_pc, .. } = &prog.instructions[for_pc].stmt {
            assert_eq!(*after_next_pc, next_pc + 1);
        }
    }

    #[test]
    fn reports_exact_1_based_line_numbers_on_syntax_and_block_errors() {
        let unknown_lbl = "10 MOV P1\n20 GOTO *MISSING\n30 END";
        let err = parse_program(unknown_lbl).unwrap_err();
        assert_eq!(err.line, 2);
        assert!(err.message.contains("*MISSING"));

        let unclosed_for = "MOV P1\nFOR M1 = 1 TO 4\n  MVS P2\nEND";
        let err = parse_program(unclosed_for).unwrap_err();
        assert_eq!(err.line, 2);
        assert!(err.message.contains("missing NEXT"));

        let bad_tuple = "P1 = (100, 200, 300)";
        let err = parse_program(bad_tuple).unwrap_err();
        assert_eq!(err.line, 1);
        assert!(err.message.contains("6 components"));
    }

    #[test]
    fn parses_hex_binary_constants_and_def_io_aliases() {
        let src = r#"
            DEF INTE iSpd
            DEF IO sensor = BIT, 3
            DEF IO lamp = BIT, 2
            iSpd = &H00FA
            SPD iSpd
            WAIT sensor = &B1
            lamp = 1
        "#;
        let prog = parse_program(src).expect("hex/binary/IO program must parse");
        assert!(prog.instructions.iter().any(|i| matches!(
            &i.stmt,
            Stmt::Wait {
                cond: Condition {
                    lhs: ScalarExpr::DigitalIn(3),
                    rhs: ScalarExpr::Number(v),
                    ..
                }
            } if (*v - 1.0).abs() < 1e-9
        )));
        assert!(prog
            .instructions
            .iter()
            .any(|i| matches!(&i.stmt, Stmt::AssignOut { bit: 2, .. })));
    }
}
