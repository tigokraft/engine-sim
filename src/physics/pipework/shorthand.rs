//! Common pieces of pipework, written out as primitives.
//!
//! Each adds its parts under `name/` and returns the ports it leaves open, for
//! the caller to join. Every size is the caller's.

use super::{Fill, Kind, Layout, Pipe};

impl Layout {
    /// `inlets` pipes into one: a chamber, then `taper` from its `a`. Returns
    /// the inlets and the outlet.
    pub fn merge(
        &mut self,
        name: &str,
        inlets: usize,
        volume: f64,
        taper: Pipe,
    ) -> (Vec<String>, String) {
        let (chamber, out) = (format!("{name}/chamber"), format!("{name}/taper"));
        self.chamber(&chamber, volume, inlets + 1);
        self.pipe(&out, taper);
        self.join(&format!("{chamber}.{}", inlets + 1), &format!("{out}.a"));
        let open = (1..=inlets).map(|i| format!("{chamber}.{i}")).collect();
        (open, format!("{out}.b"))
    }

    /// `cross` between two runs, a tee chamber on each. Returns each run's two
    /// ports; `cross` has its `a` on the first.
    pub fn link(&mut self, name: &str, cross: Pipe, tee_volume: f64) -> [[String; 2]; 2] {
        let pipe = format!("{name}/pipe");
        self.pipe(&pipe, cross);
        [(1, "a"), (2, "b")].map(|(run, end)| {
            let tee = format!("{name}/tee{run}");
            self.chamber(&tee, tee_volume, 3);
            self.join(&format!("{tee}.3"), &format!("{pipe}.{end}"));
            [format!("{tee}.1"), format!("{tee}.2")]
        })
    }

    /// A wide `chamber` pipe, then the `outlet` pipe after it.
    pub fn expansion_chamber(&mut self, name: &str, chamber: Pipe, outlet: Pipe) -> [String; 2] {
        let (wide, after) = (format!("{name}/chamber"), format!("{name}/outlet"));
        self.pipe(&wide, chamber);
        self.pipe(&after, outlet);
        self.join(&format!("{wide}.b"), &format!("{after}.a"));
        [format!("{wide}.a"), format!("{after}.b")]
    }

    /// A closed `stub` off a tee in the run. Returns the run's two ports.
    pub fn side_stub(&mut self, name: &str, stub: Pipe, tee_volume: f64) -> [String; 2] {
        let (tee, side) = (format!("{name}/tee"), format!("{name}/stub"));
        let end = format!("{name}/end");
        self.chamber(&tee, tee_volume, 3);
        self.pipe(&side, stub);
        self.add(&end, Kind::Closed);
        self.join(&format!("{tee}.3"), &format!("{side}.a"));
        self.join(&format!("{side}.b"), &format!("{end}.a"));
        [format!("{tee}.1"), format!("{tee}.2")]
    }

    /// A `neck` off a tee in the run into a closed `cavity`. Returns the run's
    /// two ports.
    pub fn helmholtz(
        &mut self,
        name: &str,
        neck: Pipe,
        cavity: Pipe,
        tee_volume: f64,
    ) -> [String; 2] {
        let (tee, narrow) = (format!("{name}/tee"), format!("{name}/neck"));
        let (wide, end) = (format!("{name}/cavity"), format!("{name}/end"));
        self.chamber(&tee, tee_volume, 3);
        self.pipe(&narrow, neck);
        self.pipe(&wide, cavity);
        self.add(&end, Kind::Closed);
        self.join(&format!("{tee}.3"), &format!("{narrow}.a"));
        self.join(&format!("{narrow}.b"), &format!("{wide}.a"));
        self.join(&format!("{wide}.b"), &format!("{end}.a"));
        [format!("{tee}.1"), format!("{tee}.2")]
    }

    /// A catalyst, or any core in a can: a cone from `pipe_area` to
    /// `face_area`, the `substrate`, and a cone back. The cones have the
    /// substrate's wall and fill.
    pub fn catalyst(
        &mut self,
        name: &str,
        pipe_area: f64,
        cone_length: f64,
        face_area: f64,
        substrate: Pipe,
    ) -> [String; 2] {
        let cone = |from, to| Pipe {
            wall: substrate.wall,
            ..Pipe::taper(
                cone_length,
                from,
                to,
                substrate.wall_temperature,
                substrate.fill,
            )
        };
        let (front, core) = (format!("{name}/front"), format!("{name}/substrate"));
        let back = format!("{name}/back");
        self.pipe(&front, cone(pipe_area, face_area));
        self.pipe(&core, substrate);
        self.pipe(&back, cone(face_area, pipe_area));
        self.join(&format!("{front}.b"), &format!("{core}.a"));
        self.join(&format!("{core}.b"), &format!("{back}.a"));
        [format!("{front}.a"), format!("{back}.b")]
    }

    /// A chamber muffler: `inlet.0` tubes into one end of the `body`, which
    /// is a duct along the box, and `outlet.0` tubes out of the other. Each
    /// end is a chamber of `end_volume`. Returns the inlets and the outlets.
    pub fn muffler(
        &mut self,
        name: &str,
        inlet: (usize, Pipe),
        body: Pipe,
        outlet: (usize, Pipe),
        end_volume: f64,
    ) -> (Vec<String>, Vec<String>) {
        let across = format!("{name}/body");
        self.pipe(&across, body);
        let mut side = |label: &str, (count, tube): (usize, Pipe), end: &str, near, far| {
            let chamber = format!("{name}/{label} end");
            self.chamber(&chamber, end_volume, count + 1);
            self.join(
                &format!("{chamber}.{}", count + 1),
                &format!("{across}.{end}"),
            );
            (1..=count)
                .map(|i| {
                    let pipe = format!("{name}/{label}{i}");
                    self.pipe(&pipe, tube);
                    self.join(&format!("{pipe}.{near}"), &format!("{chamber}.{i}"));
                    format!("{pipe}.{far}")
                })
                .collect()
        };
        let inlets = side("inlet", inlet, "a", "b", "a");
        let outlets = side("outlet", outlet, "b", "a", "b");
        (inlets, outlets)
    }

    /// A short narrow pipe, such as a turbine's throat.
    pub fn throat(
        &mut self,
        name: &str,
        length: f64,
        area: f64,
        wall_temperature: f64,
        fill: Fill,
    ) -> [String; 2] {
        let throat = format!("{name}/throat");
        self.pipe(
            &throat,
            Pipe::taper(length, area, area, wall_temperature, fill),
        );
        [format!("{throat}.a"), format!("{throat}.b")]
    }
}
