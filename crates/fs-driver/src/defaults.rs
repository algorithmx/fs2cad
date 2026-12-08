use std::collections::BTreeMap;

use fs_syntax::ast::{Annotation, Block, Expr, ExprKind, FunctionSig, ItemKind, Stmt};
use fs_syntax::{parse_module, print_expr};

use crate::error::{DriverError, Result};

pub fn extract_defaults(source: &str) -> Result<BTreeMap<String, String>> {
    let module = parse_module(source)
        .map_err(|error| DriverError::input(error.render("<studio>", source).to_string()))?;
    let mut defaults = BTreeMap::new();
    for item in &module.items {
        match &item.kind {
            ItemKind::Function(function) => process_signature(&function.sig, &mut defaults),
            ItemKind::Const(declaration) | ItemKind::Var(declaration) => {
                if let Some(initializer) = &declaration.init {
                    walk_expression(initializer, &mut defaults);
                }
            }
            _ => {}
        }
    }
    Ok(defaults)
}

fn walk_expression(expression: &Expr, defaults: &mut BTreeMap<String, String>) {
    match &expression.kind {
        ExprKind::Function(signature) => process_signature(signature, defaults),
        ExprKind::Call { callee, args } => {
            walk_expression(callee, defaults);
            for argument in args {
                walk_expression(argument, defaults);
            }
        }
        ExprKind::Paren(inner) => walk_expression(inner, defaults),
        _ => {}
    }
}

fn process_signature(signature: &FunctionSig, defaults: &mut BTreeMap<String, String>) {
    if let Some(precondition) = &signature.precondition {
        process_block(precondition, defaults);
    }
}

fn process_block(block: &Block, defaults: &mut BTreeMap<String, String>) {
    for statement in &block.stmts {
        process_statement(statement, defaults);
    }
}

fn process_statement(statement: &Stmt, defaults: &mut BTreeMap<String, String>) {
    if let fs_syntax::ast::StmtKind::Block(block) = &statement.kind {
        process_block(block, defaults);
    }
    let (Some(annotation), fs_syntax::ast::StmtKind::Expr(expression)) =
        (&statement.annotation, &statement.kind)
    else {
        return;
    };
    let Some(default) = annotation_default(annotation) else {
        return;
    };
    if let Some(parameter) = parameter_name(expression) {
        defaults.insert(parameter, print_expr(default));
    }
}

fn annotation_default(annotation: &Annotation) -> Option<&Expr> {
    for entry in &annotation.entries {
        if key(&entry.key) == Some("Default") {
            return Some(&entry.value);
        }
        if key(&entry.key) == Some("valueBounds") {
            if let ExprKind::Map(entries) = &entry.value.kind {
                for bound in entries {
                    if matches!(key(&bound.key), Some("default" | "Default")) {
                        return Some(&bound.value);
                    }
                }
            }
        }
    }
    None
}

fn parameter_name(expression: &Expr) -> Option<String> {
    match &expression.kind {
        ExprKind::Member { object, name, .. } if is_definition(object) => Some(name.name.clone()),
        ExprKind::Index { object, index } if is_definition(object) => match &index.kind {
            ExprKind::Str(name) => Some(name.clone()),
            _ => None,
        },
        ExprKind::Call { args, .. } => args.iter().find_map(parameter_name),
        ExprKind::Is { expr, .. } | ExprKind::As { expr, .. } => parameter_name(expr),
        ExprKind::Paren(inner) => parameter_name(inner),
        _ => None,
    }
}

fn is_definition(expression: &Expr) -> bool {
    matches!(&expression.kind, ExprKind::Ident(name) if name == "definition")
}

fn key(expression: &Expr) -> Option<&str> {
    match &expression.kind {
        ExprKind::Str(key) => Some(key),
        ExprKind::Ident(key) => Some(key),
        _ => None,
    }
}
