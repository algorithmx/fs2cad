use std::fmt::Write as _;
use std::path::Path;

use serde::{Deserialize, Serialize};

use crate::{all_ok, Finding, Result};

pub const DIFF_SCHEMA: &str = "fs2cad-diff/1";

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DiffReport {
    pub schema: String,
    pub ok: bool,
    pub findings: Vec<Finding>,
}

impl DiffReport {
    pub fn new(findings: Vec<Finding>) -> Self {
        Self {
            schema: DIFF_SCHEMA.to_string(),
            ok: all_ok(&findings),
            findings,
        }
    }
}

pub fn write_json_report(path: &Path, report: &DiffReport) -> Result<()> {
    let file = std::fs::File::create(path)?;
    serde_json::to_writer_pretty(file, report)?;
    Ok(())
}

pub fn write_html_report(path: &Path, report: &DiffReport) -> Result<()> {
    let mut html = String::from(
        "<!doctype html>\n<html lang=\"en\"><head><meta charset=\"utf-8\"><title>FS2CAD diff</title><style>\n\
         body{font-family:system-ui,sans-serif;margin:2rem;color:#17202a}table{border-collapse:collapse;width:100%}\
         th,td{padding:.45rem;border:1px solid #d5dbdb;text-align:left;vertical-align:top}\
         th{background:#eaf2f8}.ok{color:#1e8449}.fail{color:#b03a2e;font-weight:600}\
         code{white-space:pre-wrap;overflow-wrap:anywhere}</style></head><body>\n",
    );
    html.push_str(&format!(
        "<h1>FS2CAD differential report</h1><p>Schema: <code>{}</code></p><p class=\"{}\">Result: {}</p>",
        escape(&report.schema),
        if report.ok { "ok" } else { "fail" },
        if report.ok { "PASS" } else { "FAIL" }
    ));
    html.push_str("<table><thead><tr><th>Metric</th><th>Status</th><th>Ours</th><th>Reference</th><th>Tolerance</th><th>Detail</th></tr></thead><tbody>\n");
    for finding in &report.findings {
        let ours = finding
            .ours_value
            .as_ref()
            .map_or_else(|| finding.ours.to_string(), ToString::to_string);
        let reference = finding
            .reference_value
            .as_ref()
            .map_or_else(|| finding.reference.to_string(), ToString::to_string);
        writeln!(
            html,
            "<tr><td><code>{}</code></td><td class=\"{}\">{}</td><td><code>{}</code></td><td><code>{}</code></td><td>{:.3e}</td><td><code>{}</code></td></tr>",
            escape(&finding.metric),
            if finding.ok { "ok" } else { "fail" },
            if finding.ok { "OK" } else { "FAIL" },
            escape(&ours),
            escape(&reference),
            finding.tolerance,
            escape(&finding.detail)
        )
        .map_err(std::io::Error::other)?;
    }
    html.push_str("</tbody></table></body></html>\n");
    std::fs::write(path, html)?;
    Ok(())
}

fn escape(value: &str) -> String {
    value
        .replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
        .replace('\'', "&#39;")
}
