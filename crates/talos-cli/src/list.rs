//! `talos list`: enumerate the iceoryx2 services that are currently alive.

use anyhow::{Context, Result};
use iceoryx2::config::Config;
use iceoryx2::prelude::CallbackProgression;
use iceoryx2::service::static_config::messaging_pattern::MessagingPattern;
use iceoryx2::service::{ipc, Service as _};

struct ServiceRow {
    name: String,
    pattern: &'static str,
    type_name: String,
    nodes: usize,
}

pub fn run(all: bool) -> Result<()> {
    let mut rows = Vec::new();
    let mut hidden = 0usize;

    ipc::Service::list(Config::global_config(), |details| {
        let static_details = &details.static_details;
        let raw_name = static_details.name().as_str();

        // Talos creates one companion Event service per topic for WaitSet wake-ups. It is
        // an implementation detail, so hide it unless `--all` is requested.
        if !all && raw_name.starts_with("talos-notify/") {
            hidden += 1;
            return CallbackProgression::Continue;
        }

        let (pattern, type_name) = match static_details.messaging_pattern() {
            MessagingPattern::PublishSubscribe(_) => (
                "pub-sub",
                static_details
                    .publish_subscribe()
                    .message_type_details()
                    .payload
                    .type_name()
                    .to_string(),
            ),
            MessagingPattern::Event(_) => ("event", "-".to_owned()),
            MessagingPattern::RequestResponse(_) => ("req-res", "-".to_owned()),
            MessagingPattern::Blackboard(_) => ("blackboard", "-".to_owned()),
            _ => ("other", "-".to_owned()),
        };

        let nodes = details
            .dynamic_details
            .as_ref()
            .map_or(0, |dynamic| dynamic.nodes.len());

        rows.push(ServiceRow {
            name: format!("/{raw_name}"),
            pattern,
            type_name,
            nodes,
        });

        CallbackProgression::Continue
    })
    .context("failed to enumerate iceoryx2 services")?;

    rows.sort_by(|left, right| left.name.cmp(&right.name));

    if rows.is_empty() {
        println!("No active iceoryx2 services.");
    } else {
        let name_width = rows
            .iter()
            .map(|row| row.name.len())
            .max()
            .unwrap_or(7)
            .max("SERVICE".len());
        let type_width = rows
            .iter()
            .map(|row| row.type_name.len())
            .max()
            .unwrap_or(4)
            .max("TYPE".len());

        println!(
            "{:<name_width$}  {:<8}  {:<type_width$}  {:>5}",
            "SERVICE", "PATTERN", "TYPE", "NODES"
        );
        for row in &rows {
            println!(
                "{:<name_width$}  {:<8}  {:<type_width$}  {:>5}",
                row.name, row.pattern, row.type_name, row.nodes
            );
        }
    }

    if !all && hidden > 0 {
        println!("({hidden} internal notification service(s) hidden; use `talos list --all`)");
    }

    Ok(())
}
