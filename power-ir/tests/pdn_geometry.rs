//! Geometry extraction checked against hand calculations and explicit circuits.

use power_ir::pdn::geometry::{
    Element, ErrorKind, Extraction, Geometry, GeometryError, Location, Position, Strap, Via,
};
use power_ir::pdn::{BranchKind, Model, SolveError, SolveOptions};
use power_ir::power::{current_taps, InstancePower, Power, Report, TapMapping};

fn location(layer: &str, at: Position) -> Location {
    Location {
        layer: layer.into(),
        at,
    }
}

fn strap(layer: &str, start: Position, end: Position, width: u64) -> Strap {
    Strap {
        layer: layer.into(),
        start,
        end,
        width,
    }
}

fn via(at: Position, resistance: f64) -> Via {
    Via {
        lower: "M1".into(),
        upper: "M2".into(),
        at,
        resistance,
    }
}

fn rail() -> Geometry {
    let mut g = Geometry::default();
    g.layers.insert("M1".into(), 0.5);
    g.straps
        .insert("rail".into(), strap("M1", (20, 0), (0, 0), 2));
    g.supplies.insert("pad".into(), location("M1", (0, 0)));
    g.taps.insert("u1".into(), location("M1", (8, 0)));
    g.taps.insert("u2".into(), location("M1", (20, 0)));
    g
}

fn close(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() <= SolveOptions::default().tolerance,
        "got {actual}, expected {expected}"
    );
}

#[test]
fn two_loads_on_one_strap() {
    let mut grid = rail().build(0).unwrap();
    let pad = grid.supplies["pad"].node;
    let a = grid.taps["u1"].node;
    let b = grid.taps["u2"].node;
    assert!(grid.model.pads().is_empty());
    assert!(grid.model.current_taps().is_empty());
    assert_eq!(grid.model.node_count(), 3);
    assert_eq!(grid.model.branches().len(), 2);
    assert_eq!(grid.pieces["rail"].len(), 2);
    for (i, from, to, x0, x1, ohms) in [(0, pad, a, 0, 8, 2.0), (1, a, b, 8, 20, 3.0)] {
        let piece = &grid.pieces["rail"][i];
        assert_eq!(piece.segment, strap("M1", (x0, 0), (x1, 0), 2));
        let branch = grid.model.branches()[piece.branch];
        assert_eq!(branch.kind, BranchKind::Segment);
        assert_eq!((branch.a, branch.b), (from, to));
        assert_eq!(branch.resistance, ohms);
    }

    let report = Report {
        instances: [("u2", 0.020), ("u1", 0.010)]
            .into_iter()
            .map(|(name, watts)| InstancePower {
                instance: name.into(),
                power: Power {
                    switching_w: watts,
                    ..Power::default()
                },
            })
            .collect(),
        total: Power {
            switching_w: 0.030,
            ..Power::default()
        },
    };
    let mapping: Vec<TapMapping> = grid.tap_mappings();
    let taps = current_taps(&report, &grid.model, 1.0, &mapping).unwrap();
    grid.model.add_ideal_pad(pad, 1.0);
    for tap in taps {
        grid.model.add_current_sink(tap.node, tap.current);
    }

    // 30 mA through 2 ohms, then 20 mA through 3 ohms.
    let solution = grid.model.solve(&SolveOptions::default()).unwrap();
    close(solution.voltage(pad).unwrap(), 1.0);
    close(solution.voltage(a).unwrap(), 0.94);
    close(solution.voltage(b).unwrap(), 0.88);
}

const VIAS: [(&str, Position, f64); 4] = [
    ("v00", (0, 0), 0.1),
    ("v10", (10, 0), 0.2),
    ("v01", (0, 8), 0.3),
    ("v11", (10, 8), 0.4),
];

fn mesh() -> Geometry {
    let mut g = Geometry::default();
    g.layers.insert("M1".into(), 0.5);
    g.layers.insert("M2".into(), 0.25);
    for y in [0, 8] {
        g.straps
            .insert(format!("row{y}"), strap("M1", (-2, y), (12, y), 2));
    }
    for x in [0, 10] {
        g.straps
            .insert(format!("column{x}"), strap("M2", (x, 12), (x, -4), 4));
    }
    for (name, at, resistance) in VIAS {
        g.vias.insert(name.into(), via(at, resistance));
    }
    g.supplies.insert("pad".into(), location("M1", (-2, 0)));
    g.taps.insert("a".into(), location("M2", (10, 12)));
    g.taps.insert("b".into(), location("M1", (12, 8)));
    g
}

#[test]
fn via_grid_matches_hand_wired_network_at_every_node() {
    let mut grid = mesh().build(0).unwrap();
    let mut reference = Model::new();
    let mut nodes = std::collections::BTreeMap::new();
    // Each horizontal row has 0.5, 2.5 and 0.5 ohms in series.
    for y in [0, 8] {
        let [a, b, c, d] = [-2, 0, 10, 12].map(|x| {
            let node = reference.add_node(format!("row{y}/{x}"));
            nodes.insert(location("M1", (x, y)), node);
            node
        });
        reference
            .add_segment(a, b, 0.5)
            .add_segment(b, c, 2.5)
            .add_segment(c, d, 0.5);
    }
    // Each vertical column has 0.25, 0.5 and 0.25 ohms in series.
    for x in [0, 10] {
        let [a, b, c, d] = [-4, 0, 8, 12].map(|y| {
            let node = reference.add_node(format!("column{x}/{y}"));
            nodes.insert(location("M2", (x, y)), node);
            node
        });
        reference
            .add_segment(a, b, 0.25)
            .add_segment(b, c, 0.5)
            .add_segment(c, d, 0.25);
    }
    for (name, at, ohms) in VIAS {
        let lower = location("M1", at);
        let upper = location("M2", at);
        reference.add_via(nodes[&lower], nodes[&upper], ohms);
        let branch = grid.model.branches()[grid.vias[name]];
        assert_eq!(branch.kind, BranchKind::Via);
        assert_eq!(
            (branch.a, branch.b),
            (grid.nodes[&lower], grid.nodes[&upper])
        );
        assert_eq!(branch.resistance, ohms);
    }
    assert_eq!(grid.model.node_count(), nodes.len());
    assert_eq!(grid.model.branches().len(), reference.branches().len());
    reference
        .add_thevenin_pad(nodes[&location("M1", (-2, 0))], 1.0, 0.1)
        .add_current_sink(nodes[&location("M2", (10, 12))], 0.030)
        .add_current_sink(nodes[&location("M1", (12, 8))], 0.010);
    grid.model
        .add_thevenin_pad(grid.supplies["pad"].node, 1.0, 0.1)
        .add_current_sink(grid.taps["a"].node, 0.030)
        .add_current_sink(grid.taps["b"].node, 0.010);
    let options = SolveOptions::default();
    let expected = reference.solve(&options).unwrap();
    let actual = grid.model.solve(&options).unwrap();
    for (location, node) in nodes {
        close(
            actual.voltage(grid.nodes[&location]).unwrap(),
            expected.voltage(node).unwrap(),
        );
    }
}

fn crossing() -> Geometry {
    let mut g = Geometry::default();
    g.layers.insert("M1".into(), 1.0);
    g.layers.insert("M2".into(), 1.0);
    g.straps
        .insert("row".into(), strap("M1", (-5, 0), (5, 0), 4));
    g.straps
        .insert("column".into(), strap("M2", (0, -5), (0, 5), 4));
    g.supplies.insert("pad".into(), location("M1", (0, 0)));
    g.taps.insert("load".into(), location("M2", (0, 0)));
    g
}

#[test]
fn coincident_nodes_on_different_layers_need_a_via() {
    let mut g = crossing();
    let powered = |g: &Geometry| {
        let mut grid = g.build(0).unwrap();
        grid.model
            .add_ideal_pad(grid.supplies["pad"].node, 1.0)
            .add_current_sink(grid.taps["load"].node, 0.1);
        grid
    };
    let open = powered(&g);
    assert_ne!(open.supplies["pad"].node, open.taps["load"].node);
    let options = SolveOptions::default();
    let Err(SolveError::Unpowered { islands }) = open.model.solve(&options) else {
        panic!("the column must be isolated without a via");
    };
    assert_eq!(islands.len(), 1);
    assert_eq!(islands[0].nodes.len(), 3);
    for y in [-5, 0, 5] {
        let expected = open.nodes[&location("M2", (0, y))];
        assert!(islands[0].nodes.iter().any(|n| n.id == expected));
    }

    g.vias.insert("join".into(), via((0, 0), 0.5));
    let joined = powered(&g);
    let solution = joined.model.solve(&options).unwrap();
    close(solution.voltage(joined.taps["load"].node).unwrap(), 0.95);
}

#[test]
fn same_layer_crossings_and_tees_split_both_centrelines() {
    let mut g = Geometry::default();
    g.layers.insert("M1".into(), 1.0);
    g.straps
        .insert("row".into(), strap("M1", (-5, 0), (5, 0), 1));
    g.straps
        .insert("cross".into(), strap("M1", (0, 2), (0, -2), 1));
    g.straps
        .insert("tee".into(), strap("M1", (3, 0), (3, 2), 1));
    g.supplies.insert("pad".into(), location("M1", (0, -2)));
    g.taps.insert("load".into(), location("M1", (3, 2)));
    let mut grid = g.build(0).unwrap();
    assert_eq!(grid.pieces["row"].len(), 3);
    assert_eq!(grid.pieces["cross"].len(), 2);
    assert_eq!(grid.pieces["tee"].len(), 1);
    assert_eq!(grid.model.node_count(), 7);
    grid.model
        .add_ideal_pad(grid.supplies["pad"].node, 1.0)
        .add_current_sink(grid.taps["load"].node, 0.010);
    let solution = grid.model.solve(&SolveOptions::default()).unwrap();
    for (at, expected) in [((0, 0), 0.98), ((3, 0), 0.95), ((3, 2), 0.93)] {
        close(
            solution.voltage(grid.nodes[&location("M1", at)]).unwrap(),
            expected,
        );
    }
}

#[test]
fn input_order_and_strap_direction_leave_indices_and_voltages_unchanged() {
    let g = mesh();
    let mut reordered = Geometry::default();
    for (name, strap) in g.straps.iter().rev() {
        let mut reversed = strap.clone();
        std::mem::swap(&mut reversed.start, &mut reversed.end);
        reordered.straps.insert(name.clone(), reversed);
    }
    reordered.layers.extend(g.layers.clone().into_iter().rev());
    reordered.vias.extend(g.vias.clone().into_iter().rev());
    reordered.supplies = g.supplies.clone();
    reordered.taps.extend(g.taps.clone().into_iter().rev());

    let a = g.build(0).unwrap();
    let b = reordered.build(0).unwrap();
    assert_eq!(a.model.nodes(), b.model.nodes());
    assert_eq!(a.pieces, b.pieces);
    assert_eq!(a.vias, b.vias);
    // NodeIds belong to one model. Only their indices should match.
    let branches = |grid: &Extraction| {
        grid.model
            .branches()
            .iter()
            .map(|e| (e.a.index(), e.b.index(), e.kind, e.resistance))
            .collect::<Vec<_>>()
    };
    assert_eq!(branches(&a), branches(&b));
    let voltages = |mut grid: Extraction| {
        grid.model
            .add_ideal_pad(grid.supplies["pad"].node, 1.0)
            .add_current_sink(grid.taps["a"].node, 0.030)
            .add_current_sink(grid.taps["b"].node, 0.010);
        grid.model
            .solve(&SolveOptions::default())
            .unwrap()
            .voltages()
            .map(|(_, v)| v)
            .collect::<Vec<_>>()
    };
    assert_eq!(voltages(a), voltages(b));
}

#[test]
fn abutting_pieces_preserve_the_original_voltages() {
    let mut split = rail();
    split.straps.clear();
    for (name, from, to) in [("c", 20, 15), ("a", 0, 3), ("b", 15, 3)] {
        split
            .straps
            .insert(name.into(), strap("M1", (from, 0), (to, 0), 2));
    }
    let mut a = rail().build(0).unwrap();
    let mut b = split.build(0).unwrap();
    assert_eq!(b.model.node_count(), 5);
    for grid in [&mut a, &mut b] {
        grid.model
            .add_ideal_pad(grid.supplies["pad"].node, 1.0)
            .add_current_sink(grid.taps["u1"].node, 0.010)
            .add_current_sink(grid.taps["u2"].node, 0.020);
    }
    let options = SolveOptions::default();
    let whole = a.model.solve(&options).unwrap();
    let divided = b.model.solve(&options).unwrap();
    for (at, id) in a.nodes {
        close(
            divided.voltage(b.nodes[&at]).unwrap(),
            whole.voltage(id).unwrap(),
        );
    }
}

#[test]
fn extra_points_preserve_total_resistance_and_coincident_points_share_a_node() {
    let mut g = rail();
    g.taps.clear();
    for i in 0..=20 {
        let grid = g.build(0).unwrap();
        assert_eq!(grid.model.branches().len(), i.max(1) as usize);
        close(
            grid.model.branches().iter().map(|b| b.resistance).sum(),
            5.0,
        );
        g.taps.insert(format!("t{i}"), location("M1", (i, 0)));
    }
    g.taps.insert("also".into(), location("M1", (8, -2)));
    let grid = g.build(2).unwrap();
    assert_eq!(grid.supplies["pad"].node, grid.taps["t0"].node);
    assert_eq!(grid.taps["also"].node, grid.taps["t8"].node);
    assert_eq!(grid.taps["also"].distance, 2);
    assert_eq!(grid.taps["t8"].distance, 0);
    assert_eq!(grid.model.node_count(), 21);
    assert_eq!(grid.tap_mappings().len(), 22);
    assert!(grid
        .model
        .branches()
        .iter()
        .all(|b| b.a != b.b && b.resistance == 0.25));
}

fn rejected(g: &Geometry, limit: u64, element: Element, name: &str, kind: ErrorKind) {
    let error = g.build(limit).unwrap_err();
    assert!(error.to_string().contains(name), "{error}");
    assert_eq!(
        error,
        GeometryError {
            element,
            name: name.into(),
            kind
        }
    );
}

#[test]
fn touching_edges_stay_isolated_and_projection_ties_use_coordinates() {
    let mut g = Geometry::default();
    g.layers.insert("M1".into(), 1.0);
    // The smaller x wins even though its name sorts last. The tap is an
    // equal distance from both lines, exactly on their drawn edges.
    for (name, x) in [("a", 2), ("z", -2)] {
        g.straps
            .insert(name.into(), strap("M1", (x, -5), (x, 5), 4));
    }
    g.taps.insert("mid".into(), location("M1", (0, 1)));
    g.supplies.insert("pad".into(), location("M1", (-3, -5)));
    let mut grid = g.build(2).unwrap();
    assert_eq!(grid.taps["mid"].at, (-2, 1));
    assert_eq!(grid.taps["mid"].distance, 2);
    assert_eq!(grid.supplies["pad"].at, (-2, -5));
    assert_eq!(grid.supplies["pad"].distance, 1);
    grid.model.add_ideal_pad(grid.supplies["pad"].node, 1.0);
    assert!(matches!(
        grid.model.solve(&SolveOptions::default()),
        Err(SolveError::Unpowered { .. })
    ));
    rejected(
        &g,
        1,
        Element::Tap,
        "mid",
        ErrorKind::PointTooFar {
            layer: "M1".into(),
            limit: 1,
        },
    );
}

#[test]
fn projection_matches_a_search_over_every_metal_position() {
    // Two disjoint spans on one line, a crossing and a separate column.
    let mut g = Geometry::default();
    g.layers.insert("M1".into(), 1.0);
    let mut metal = Vec::new();
    for (name, (x0, y0), (x1, y1)) in [
        ("left", (-4, 0), (-2, 0)),
        ("right", (1, 0), (4, 0)),
        ("cross", (3, -3), (3, 1)),
        ("top", (-1, 1), (-1, 4)),
    ] {
        g.straps
            .insert(name.into(), strap("M1", (x0, y0), (x1, y1), 1));
        for x in x0..=x1 {
            for y in y0..=y1 {
                metal.push((x, y));
            }
        }
    }
    for x in -5..=5 {
        for y in -5..=5 {
            g.taps.insert(format!("{x},{y}"), location("M1", (x, y)));
        }
    }
    let grid = g.build(10).unwrap();
    for (name, point) in &g.taps {
        let (x, y) = point.at;
        let expected = metal
            .iter()
            .map(|&(a, b)| (x.abs_diff(a) + y.abs_diff(b), (a, b)))
            .min()
            .unwrap();
        let tap = grid.taps[name];
        assert_eq!((tap.distance, tap.at), expected, "{point:?}");
        assert_eq!(tap.node, grid.nodes[&location("M1", tap.at)]);
    }
}

#[test]
fn endpoint_movement_uses_manhattan_distance_and_only_the_named_layer() {
    let mut g = rail();
    g.layers.insert("M2".into(), 0.5);
    g.straps
        .insert("other".into(), strap("M2", (23, 0), (23, 6), 1));
    g.supplies.insert("pad".into(), location("M1", (23, 4)));
    rejected(
        &g,
        6,
        Element::Supply,
        "pad",
        ErrorKind::PointTooFar {
            layer: "M1".into(),
            limit: 6,
        },
    );
    let grid = g.build(7).unwrap();
    assert_eq!(grid.supplies["pad"].at, (20, 0));
    assert_eq!(grid.supplies["pad"].distance, 7);
    assert_eq!(grid.supplies["pad"].node, grid.taps["u2"].node);
}

#[test]
fn invalid_straps_and_overlaps_name_the_strap() {
    for (bad, kind) in [
        (strap("M1", (0, 0), (1, 0), 0), ErrorKind::ZeroWidth),
        (strap("M1", (0, 0), (0, 0), 1), ErrorKind::ZeroLength),
        (strap("M1", (0, 0), (1, -1), 1), ErrorKind::Diagonal),
        (
            strap("M1", (0, i64::MAX), (0, i64::MIN), 1),
            ErrorKind::CoordinateOverflow,
        ),
        (
            strap("M1", (21, 0), (19, 0), 1),
            ErrorKind::Overlap("rail".into()),
        ),
        (
            strap("M1", (3, 0), (4, 0), 3),
            ErrorKind::Overlap("rail".into()),
        ),
        (
            strap("M3", (0, 0), (1, 0), 1),
            ErrorKind::UnknownLayer("M3".into()),
        ),
    ] {
        let mut g = rail();
        g.straps.insert("bad".into(), bad);
        rejected(&g, 0, Element::Strap, "bad", kind);
    }
}

#[test]
fn via_needs_two_distinct_layers_and_exact_hits_even_with_point_snapping() {
    let mut g = crossing();
    for (at, layer) in [((1, 0), "M2"), ((0, -1), "M1")] {
        g.vias.insert("cut".into(), via(at, 1.0));
        rejected(
            &g,
            10,
            Element::Via,
            "cut",
            ErrorKind::ViaOffMetal(layer.into()),
        );
    }
    for (upper, kind) in [
        ("M1", ErrorKind::SameLayer),
        ("M9", ErrorKind::UnknownLayer("M9".into())),
    ] {
        g.vias.insert(
            "cut".into(),
            Via {
                upper: upper.into(),
                ..via((0, 0), 1.0)
            },
        );
        rejected(&g, 0, Element::Via, "cut", kind);
    }
}

#[test]
fn sheet_via_and_computed_resistances_must_be_finite_and_positive() {
    for bad in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let mut g = crossing();
        g.layers.insert("M2".into(), bad);
        rejected(&g, 0, Element::Layer, "M2", ErrorKind::InvalidResistance);
        let mut g = crossing();
        g.vias.insert("cut".into(), via((0, 0), bad));
        rejected(&g, 0, Element::Via, "cut", ErrorKind::InvalidResistance);
    }
    let mut g = rail();
    g.layers.insert("M1".into(), f64::MAX);
    rejected(&g, 0, Element::Strap, "rail", ErrorKind::InvalidResistance);
    g.layers.insert("M1".into(), f64::from_bits(1));
    g.straps.get_mut("rail").unwrap().width = 32;
    rejected(&g, 0, Element::Strap, "rail", ErrorKind::InvalidResistance);
}

#[test]
fn missing_and_empty_point_layers_are_distinct_errors() {
    let mut g = rail();
    g.taps.insert("elsewhere".into(), location("M3", (8, 0)));
    rejected(
        &g,
        1,
        Element::Tap,
        "elsewhere",
        ErrorKind::UnknownLayer("M3".into()),
    );
    g.layers.insert("M3".into(), 1.0);
    rejected(
        &g,
        1,
        Element::Tap,
        "elsewhere",
        ErrorKind::PointTooFar {
            layer: "M3".into(),
            limit: 1,
        },
    );
}

#[test]
fn farther_strap_inside_search_square_does_not_turn_a_miss_into_overflow() {
    let mut g = Geometry::default();
    g.layers.insert("M1".into(), 1.0);
    g.straps.insert(
        "near".into(),
        strap("M1", (1, i64::MIN), (1, i64::MIN + 1), 1),
    );
    g.straps
        .insert("far".into(), strap("M1", (0, 0), (1, 0), 1));
    g.taps
        .insert("load".into(), location("M1", (i64::MIN, i64::MIN)));

    let limit = 1_u64 << 63;
    rejected(
        &g,
        limit,
        Element::Tap,
        "load",
        ErrorKind::PointTooFar {
            layer: "M1".into(),
            limit,
        },
    );

    let grid = g.build(limit + 1).unwrap();
    assert_eq!(grid.taps["load"].at, (1, i64::MIN));
    assert_eq!(grid.taps["load"].distance, limit + 1);
}

#[test]
fn extreme_coordinates_do_not_wrap_or_hide_a_nearer_candidate() {
    let mut g = Geometry::default();
    g.layers.insert("M1".into(), 1.0);
    g.straps
        .insert("far".into(), strap("M1", (i64::MIN, -1), (i64::MIN, -2), 1));
    g.taps.insert("end".into(), location("M1", (i64::MAX, 0)));
    rejected(
        &g,
        u64::MAX,
        Element::Tap,
        "end",
        ErrorKind::CoordinateOverflow,
    );

    // The nearest distance fits exactly in a u64. A wrapped distance to
    // the far strap would be zero and would win this comparison.
    g.straps
        .insert("near".into(), strap("M1", (i64::MIN, 0), (i64::MIN, 1), 1));
    let grid = g.build(u64::MAX).unwrap();
    assert_eq!(grid.taps["end"].at, (i64::MIN, 0));
    assert_eq!(grid.taps["end"].distance, u64::MAX);
}
