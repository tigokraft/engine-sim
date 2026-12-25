//! The one muffler both banks end in.
//!
//! Each bank's pipe runs into a perforated, packed tube inside the shell and
//! empties into the common chamber; each outlet leaves the chamber through a
//! packed tube of its own and ends in a tailpipe. The chamber is a duct along
//! the box, so that waves cross it, between two junctions where the tubes open
//! into it. What the tubes and their packing take up is taken off the volume.

use crate::physics::gas_duct::End;
use crate::physics::gas_junction::Port;
use crate::physics::plumbing::{Muffler, MufflerTube};

use super::{Builder, Pending, Station};
use crate::materials::Wall;
use crate::physics::gas_exhaust::walls::Part;

/// Share of the chamber at each of its ends, where the tubes open into it [-].
const END_SHARE: f64 = 0.15;
/// The least of the shell's volume left as open chamber [-].
const LEAST_CHAMBER: f64 = 0.2;

fn tube_area(tube: &MufflerTube) -> f64 {
    std::f64::consts::FRAC_PI_4 * tube.diameter * tube.diameter
}

/// Volume a tube and its packing take out of the shell [m^3].
fn envelope(tube: &MufflerTube) -> f64 {
    let shell = tube.diameter + 2.0 * tube.packing_thickness;
    std::f64::consts::FRAC_PI_4 * shell * shell * tube.length
}

/// Gas volume of the open chamber of a muffler fed by `inlets` pipes [m^3].
pub fn chamber_volume(muffler: &Muffler, inlets: usize) -> f64 {
    let tubes = inlets as f64 * envelope(&muffler.inlet)
        + muffler.outlets.max(1) as f64 * envelope(&muffler.outlet);
    (muffler.volume - tubes).max(LEAST_CHAMBER * muffler.volume)
}

impl Builder {
    /// One tube through the shell, after what is pending.
    fn tube(
        &mut self,
        pending: &mut Pending,
        tube: &MufflerTube,
        share: f64,
        temperature: f64,
    ) -> usize {
        let id = self.pipe(
            pending,
            tube.length,
            tube_area(tube),
            Station::Tail,
            temperature,
        );
        self.share_last(share);
        self.line(id, tube.packing_thickness);
        id
    }

    /// Ends every bank's chain in the muffler and returns a chain for each of
    /// its outlets.
    pub(super) fn muffler(
        &mut self,
        chains: Vec<Pending>,
        muffler: &Muffler,
        shell: Option<(Part, Wall)>,
        temperature: f64,
    ) -> Vec<Pending> {
        let banks = chains.len();
        let outlets = muffler.outlets.max(1);
        let volume = chamber_volume(muffler, banks);
        let mut inlets: Vec<Port> = Vec::new();
        let at = chains.iter().map(|chain| chain.at).fold(0.0, f64::max);
        // The tubes are inside the shell: none of their own.
        self.shell = None;
        for mut pending in chains {
            let id = self.tube(
                &mut pending,
                &muffler.inlet,
                1.0 / banks as f64,
                temperature,
            );
            inlets.extend(pending.ports);
            // Flow turned back enters the inlet tube from the chamber.
            self.entries.push((id, End::Right));
        }
        let across = volume * (1.0 - 2.0 * END_SHARE) / muffler.length;
        (self.shell, self.branch, self.at) = (shell, 0, at);
        let chamber = self.duct(muffler.length, across, across, Station::Tail, temperature);
        self.shell = None;
        self.share_last(1.0);
        inlets.push((chamber, End::Left));
        self.network.add_junction(END_SHARE * volume, &inlets);

        let mut leaving = vec![(chamber, End::Right)];
        let mut out = Vec::with_capacity(outlets);
        for _ in 0..outlets {
            let tube = &muffler.outlet;
            let area = tube_area(tube);
            let id = self.duct(tube.length, area, area, Station::Tail, temperature);
            self.share_last(1.0 / outlets as f64);
            self.line(id, tube.packing_thickness);
            leaving.push((id, End::Left));
            self.entries.push((id, End::Left));
            let leaves = at + muffler.length + tube.length;
            out.push(Pending::end((id, End::Right), leaves));
        }
        self.network.add_junction(END_SHARE * volume, &leaving);
        out
    }
}
