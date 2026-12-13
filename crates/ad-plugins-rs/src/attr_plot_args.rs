//! `NDAttrPlotConfig`'s positional-argument mapping, kept apart from the
//! command that installs it.
//!
//! The mapping is the parity-critical half of that command and it is pure:
//! `&[ArgValue]` in, seven fields out, no port manager, no IOC, no reactor. It
//! lives here rather than in `crate::ioc` because that module is gated on
//! `tokio_backend` — it stands an IOC up on `epics_ca_rs::server::ioc_app`,
//! which the reactor-free backend does not have — and a gate sized for the
//! `IocApplication` type surface took this parsing and its three boundary
//! cases down with it.
//!
//! The predicate here is `not(epics_embedded_target)` instead, which is what
//! [`ArgValue`] itself is gated on: the iocsh registry is absent on RTEMS,
//! not reactor-dependent, so a host `exec_backend` build
//! keeps both it and this.
//!
//! `crate::ioc` is named in a code span rather than linked for the same
//! reason this module exists: it is not there to link to in the very
//! configuration this paragraph is explaining.

use ad_core_rs::plugin::runtime::ArraySource;
use epics_base_rs::server::iocsh::registry::{ArgValue, ival, sval};

/// Parsed `NDAttrPlotConfig` arguments.
pub struct AttrPlotArgs {
    pub port_name: String,
    pub n_attributes: usize,
    pub cache_size: usize,
    pub n_data_blocks: usize,
    pub source: ArraySource,
    pub queue_size: i32,
    pub blocking_callbacks: i32,
}

/// Parse `NDAttrPlotConfig` positional args in C order
/// (`NDPluginAttrPlot.cpp:308`): `port, n_attributes, cache_size,
/// n_selected_blocks, in_port, in_addr, queue_size, blockingCallbacks, ...`.
///
/// An omitted integer is C's `args[i].ival` 0 (`NDPluginAttrPlot.cpp:348`);
/// the runtime floors `queue_size` as C does. A `cache_size` below 1 is
/// refused: C's CircularBuffer takes `% max_length_` of it on the first frame
/// (CircularBuffer.h:36), which crashes the IOC.
pub fn parse_attr_plot_args(args: &[ArgValue]) -> Result<AttrPlotArgs, String> {
    let port_name = match sval(args, 0) {
        Some(s) if !s.is_empty() => s.to_str()?.to_owned(),
        _ => return Err("NDAttrPlotConfig: portName required".into()),
    };
    let count = |i: usize| ival(args, i).max(0) as usize;
    let cache_size = match ival(args, 2) {
        n if n >= 1 => n as usize,
        n => {
            return Err(format!(
                "NDAttrPlotConfig: cache_size {n} must be at least 1"
            ));
        }
    };
    let port = sval(args, 4).map_or(Ok(String::new()), |s| s.to_str().map(str::to_owned))?;
    Ok(AttrPlotArgs {
        port_name,
        n_attributes: count(1),
        cache_size,
        n_data_blocks: count(3),
        source: ArraySource {
            port,
            addr: ival(args, 5) as i32,
        },
        queue_size: ival(args, 6) as i32,
        blocking_callbacks: ival(args, 7) as i32,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_attr_plot_args_maps_c_positional_order() {
        // C NDAttrPlotConfig(port, n_attributes, cache_size, n_selected_blocks,
        // in_port, in_addr, queue_size, ...) — NDPluginAttrPlot.cpp:308. The
        // distinct order (n_attributes/cache/blocks before in_port, queue at
        // index 6) is the parity-critical mapping this guards.
        let args = vec![
            ArgValue::String("AP1".into()),
            ArgValue::Int(10),               // n_attributes
            ArgValue::Int(500),              // cache_size
            ArgValue::Int(3),                // n_selected_blocks
            ArgValue::String("DET1".into()), // in_port
            ArgValue::Int(0),                // in_addr
            ArgValue::Int(50),               // queue_size
            ArgValue::Int(0),                // blocking_callbacks
        ];
        let p = parse_attr_plot_args(&args).unwrap();
        assert_eq!(p.port_name, "AP1");
        assert_eq!(p.n_attributes, 10);
        assert_eq!(p.cache_size, 500);
        assert_eq!(p.n_data_blocks, 3);
        assert_eq!(p.source.port, "DET1");
        assert_eq!(p.queue_size, 50);
    }

    #[test]
    fn parse_attr_plot_args_requires_port_name() {
        assert!(parse_attr_plot_args(&[]).is_err());
        assert!(parse_attr_plot_args(&[ArgValue::String(Default::default())]).is_err());
        assert!(parse_attr_plot_args(&[ArgValue::Int(1)]).is_err());
    }

    #[test]
    fn parse_attr_plot_args_reads_an_absent_int_as_c_zero() {
        // C hands every omitted `iocshArgInt` over as 0 (NDPluginAttrPlot.cpp:348).
        let args = vec![
            ArgValue::String("AP2".into()),
            ArgValue::Missing, // n_attributes absent
            ArgValue::Int(1),
        ];
        let p = parse_attr_plot_args(&args).unwrap();
        assert_eq!(p.n_attributes, 0, "absent n_attributes is iocsh's 0");
        assert_eq!(p.n_data_blocks, 0, "absent n_data_blocks is iocsh's 0");
        assert_eq!(p.source.port, "", "absent in_port -> empty");
        // iocsh hands C an absent int as 0, which the runtime floors to 1.
        assert_eq!(p.queue_size, 0, "absent queue_size is iocsh's 0");
    }

    #[test]
    fn parse_attr_plot_args_refuses_a_cache_below_one() {
        for cache in [ArgValue::Missing, ArgValue::Int(0), ArgValue::Int(-3)] {
            let args = vec![ArgValue::String("AP3".into()), ArgValue::Int(4), cache];
            assert!(parse_attr_plot_args(&args).is_err());
        }
        let args = vec![
            ArgValue::String("AP3".into()),
            ArgValue::Int(4),
            ArgValue::Int(1),
        ];
        assert_eq!(parse_attr_plot_args(&args).unwrap().cache_size, 1);
    }
}
