//! A built exhaust: its network, and what the rest of the exhaust needs to
//! know about its ducts.

use crate::physics::gas_exhaust::walls::ShellRun;
use crate::physics::gas_junction::{GasNetwork, Port};

/// Which wall temperature and share of the flow a duct has.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Station {
    /// The primary of this cylinder.
    Primary(usize),
    /// Between the collector and the silencers.
    Collector,
    /// The silencers and the tailpipe.
    Tail,
}

/// A duct and where it sits.
#[derive(Debug, Clone, Copy)]
pub struct DuctInfo {
    pub duct: usize,
    pub station: Station,
    /// Mean bore [m].
    pub diameter: f64,
    /// Share of the engine's mean flow it carries, past the primaries [-].
    pub share: f64,
}

/// A built exhaust.
#[derive(Debug, Clone)]
pub struct ExhaustDucts {
    pub network: GasNetwork,
    /// The network's valve for each cylinder.
    pub valves: Vec<usize>,
    /// Each cylinder's primary duct; the valve is on its left end.
    pub primaries: Vec<usize>,
    /// Each mouth's tailpipe duct, whose right end it is: one a bank, or one
    /// for each outlet of a shared muffler.
    pub tailpipes: Vec<usize>,
    pub ducts: Vec<DuctInfo>,
    /// The ducts with a shell of their own, in the order built.
    pub shells: Vec<ShellRun>,
    /// The tube ends that open into a space the flow separates on entering
    /// from: a muffler's chamber, or the open air at a mouth.
    pub entries: Vec<Port>,
}
