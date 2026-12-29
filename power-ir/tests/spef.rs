//! Analytical checks of `power_ir::spef` against hand-computed values:
//! units and their SI scales, name resolution, lumped and distributed
//! blocks with a mirrored coupling capacitor, every typed error, the
//! constructs outside the subset, and the annotation of a netlist.

use power_ir::power::{Activity, Net, Netlist};
use power_ir::spef::{
    annotate, parse, Annotation, Connection, ConnectionKind, Direction, Error, Net as SpefNet,
    Resistor, Spef, Unannotated, Unsupported, UnsupportedRecord,
};

/// The header every fixture starts with: ten lines, the units among them.
const HEADER: &str = "*SPEF \"IEEE 1481-1999\"\n\
                      *DESIGN \"top\"\n\
                      *DIVIDER /\n\
                      *DELIMITER :\n\
                      *BUS_DELIMITER [ ]\n\
                      *T_UNIT 1 PS\n\
                      *C_UNIT 1 FF\n\
                      *R_UNIT 1 OHM\n\
                      *L_UNIT 1 HENRY\n\n";

/// The first line of the body of a fixture built on [`HEADER`].
const BODY_LINE: usize = 11;

/// A block with a ground capacitor, a capacitor between two nodes of the
/// net and a resistor; its declared total is the sum of its records.
const BLOCK: &str = "*D_NET n1 2.5\n\
                     *CONN\n\
                     *P n1 I\n\
                     *CAP\n\
                     1 n1:1 1.5\n\
                     2 n1:1 n1:2 1\n\
                     *RES\n\
                     1 n1:1 n1:2 10\n\
                     *END\n";

/// The unit records of [`HEADER`], replaced by `units`, then [`BLOCK`].
fn with_units(units: &str) -> String {
    HEADER.replace(
        "*T_UNIT 1 PS\n*C_UNIT 1 FF\n*R_UNIT 1 OHM\n*L_UNIT 1 HENRY\n",
        units,
    ) + BLOCK
}

/// The 1-based line of the first line of `text` that holds `needle`.
fn line_of(text: &str, needle: &str) -> usize {
    text.lines()
        .position(|line| line.contains(needle))
        .map_or_else(
            || panic!("no line holds {needle:?}"),
            |position| position + 1,
        )
}

/// Whether `actual` is `expected` within `1e-15` relative error.
fn assert_close(actual: f64, expected: f64, what: &str) {
    let relative = (actual - expected).abs() / actual.abs().max(expected.abs());
    assert!(
        actual == expected || relative <= 1e-15,
        "{what}: {actual:e} against {expected:e}, {relative:e} relative"
    );
}

/// The one block of a fixture that reads without error.
fn one(text: &str) -> SpefNet {
    let spef = parse(text).unwrap_or_else(|error| panic!("{error}"));
    assert_eq!(spef.nets.len(), 1, "{spef:?}");
    assert!(spef.unsupported.is_empty(), "{spef:?}");
    spef.nets.into_iter().next().expect("one net")
}

/// The error of a fixture that does not read, with its line checked
/// against the line of `needle`.
fn fails(text: &str, needle: &str, error: Error) {
    match parse(text) {
        Ok(spef) => panic!("read without error: {spef:?}"),
        Err(found) => {
            assert_eq!(found, error, "{found}");
            assert_eq!(found.line(), line_of(text, needle), "{found}");
        }
    }
}

/// The error of a fixture that does not read, found at `line`.
fn fails_at(text: &str, line: usize, error: Error) {
    match parse(text) {
        Ok(spef) => panic!("read without error: {spef:?}"),
        Err(found) => {
            assert_eq!(found, error, "{found}");
            assert_eq!(found.line(), line, "{found}");
        }
    }
}

/// A netlist whose nets are `nets`, a name and a wire capacitance in
/// femtofarads, in that order and without instances.
fn netlist(nets: &[(&str, f64)]) -> Netlist {
    Netlist {
        supply_v: 1.0,
        default_activity: Activity::vectorless(1.0),
        nets: nets
            .iter()
            .map(|(name, wire_f)| Net {
                name: (*name).to_owned(),
                wire_capacitance_f: wire_f * 1e-15,
                slew_s: 0.0,
                activity: None,
            })
            .collect(),
        instances: Vec::new(),
    }
}

/// Whether every net of `netlist` has the name and the wire capacitance of
/// the entry of `expected` at its position, within `1e-15` relative error.
fn assert_wires(netlist: &Netlist, expected: &[(&str, f64)]) {
    assert_eq!(netlist.nets.len(), expected.len());
    for (net, (name, wire_capacitance_f)) in netlist.nets.iter().zip(expected) {
        assert_eq!(net.name, *name);
        assert_close(net.wire_capacitance_f, *wire_capacitance_f, name);
    }
}

/// The names and kept values of the unannotated nets, then the nets of the
/// file outside the netlist.
fn listed(annotation: &Annotation) -> (Vec<(&str, f64)>, Vec<&str>) {
    (
        annotation
            .unannotated
            .iter()
            .map(|net| (net.net.as_str(), net.wire_capacitance_f))
            .collect(),
        annotation.spef_only.iter().map(String::as_str).collect(),
    )
}

#[test]
fn the_header_is_read() {
    let spef = parse(&with_units("*UNITS TIME US CAP PF RES KOH IND NH\n")).expect("reads");
    assert_eq!(spef.header.design, "top");
    assert_eq!(spef.header.version, "IEEE 1481-1999");
    assert_eq!(spef.header.divider, '/');
    assert_eq!(spef.header.delimiter, ':');
    assert_eq!(spef.header.bus_delimiters, ('[', ']'));
    assert_close(spef.header.units.time_s, 1e-6, "time");
    assert_close(spef.header.units.capacitance_f, 1e-12, "capacitance");
    assert_close(spef.header.units.resistance_ohm, 1e3, "resistance");
    assert_close(spef.header.units.inductance_h, 1e-9, "inductance");
}

#[test]
fn the_name_syntax_defaults_and_is_declared() {
    let text = "*SPEF \"IEEE 1481-2009\"\n*DESIGN \"d\"\n\n*D_NET a 1\n*END\n";
    let spef = parse(text).expect("reads");
    assert_eq!((spef.header.divider, spef.header.delimiter), ('/', ':'));
    assert_eq!(spef.header.bus_delimiters, ('[', ']'));

    let text = concat!(
        "*SPEF \"IEEE 1481-2009\"\n*DESIGN \"d\"\n*DIVIDER .\n*DELIMITER |\n",
        "*BUS_DELIMITER < >\n*D_NET a<3> 1\n*CONN\n*I u1|Z B\n*END\n",
    );
    let spef = parse(text).expect("reads");
    assert_eq!((spef.header.divider, spef.header.delimiter), ('.', '|'));
    assert_eq!(spef.header.bus_delimiters, ('<', '>'));
    assert_eq!(spef.net("a<3>").expect("the net").line, 6);
    assert_eq!(spef.nets[0].connections[0].name, "u1|Z");

    let text = concat!(
        "*SPEF \"IEEE 1481-2009\"\n*DESIGN \"d\"\n*BUS_DELIMITER \"{}\"\n",
        "*D_NET a 1\n*END\n",
    );
    assert_eq!(
        parse(text).expect("reads").header.bus_delimiters,
        ('{', '}')
    );
}

#[test]
fn femtofarads_and_picofarads_scale_to_farads() {
    for (units, expected_f) in [
        ("*C_UNIT 1 FF\n", 2.5e-15),
        ("*C_UNIT 1 PF\n", 2.5e-12),
        ("*C_UNIT 1000 FF\n", 2.5e-12),
        ("*C_UNIT 0.001 PF\n", 2.5e-15),
        ("*UNITS TIME NS CAP FF\n", 2.5e-15),
        ("*UNITS TIME NS CAP PF\n", 2.5e-12),
        ("*UNITS CAP PF RES OHM TIME NS IND NH\n", 2.5e-12),
        ("*T_UNIT 1 NS\n*L_UNIT 1 HENRY\n", 2.5e-12),
    ] {
        let text = with_units(units);
        let spef = parse(&text).unwrap_or_else(|error| panic!("{units:?}: {error}"));
        let net = &spef.nets[0];
        assert_close(net.declared_total_f, expected_f, units);
        assert_close(net.summed_f.expect("distributed"), expected_f, units);
        assert_close(net.capacitors[0].capacitance_f, 0.6 * expected_f, units);
        assert_close(net.wire_capacitance_f(), expected_f, units);
    }
}

#[test]
fn ohms_and_kilohms_scale_to_ohms() {
    for (units, expected_ohm) in [
        ("*R_UNIT 1 OHM\n", 10.0),
        ("*R_UNIT 1 KOHM\n", 1e4),
        ("*R_UNIT 1 KOH\n", 1e4),
        ("*R_UNIT 2.5 OHM\n", 25.0),
        ("*UNITS TIME NS CAP PF RES KOH\n", 1e4),
        ("*UNITS TIME PS CAP FF RES KOHM\n", 1e4),
        ("*T_UNIT 1 PS\n*C_UNIT 1 FF\n", 10.0),
    ] {
        let text = with_units(units);
        let spef = parse(&text).unwrap_or_else(|error| panic!("{units:?}: {error}"));
        let resistor = &spef.nets[0].resistors[0];
        assert_close(resistor.resistance_ohm, expected_ohm, units);
        assert_eq!(
            (resistor.from.as_str(), resistor.to.as_str()),
            ("n1:1", "n1:2")
        );
    }
}

#[test]
fn a_block_keeps_its_records_in_file_order() {
    let net = one(&with_units(
        "*T_UNIT 1 PS\n*C_UNIT 1 FF\n*R_UNIT 1 OHM\n*L_UNIT 1 HENRY\n",
    ));
    assert_eq!(net.name, "n1");
    assert_eq!(net.line, BODY_LINE);
    assert_eq!(
        net.connections,
        vec![Connection {
            name: "n1".to_owned(),
            kind: ConnectionKind::Port,
            direction: Direction::Input,
            line: BODY_LINE + 2,
        }]
    );
    assert_eq!(net.capacitors.len(), 2);
    let ground = &net.capacitors[0];
    assert_eq!(
        (ground.node.as_str(), ground.other.as_deref(), ground.line),
        ("n1:1", None, BODY_LINE + 4)
    );
    assert_close(ground.capacitance_f, 1.5e-15, "the ground capacitor");
    let between = &net.capacitors[1];
    assert_eq!(
        (
            between.node.as_str(),
            between.other.as_deref(),
            between.line
        ),
        ("n1:1", Some("n1:2"), BODY_LINE + 5)
    );
    assert_close(between.capacitance_f, 1e-15, "the capacitor between nodes");
    assert_eq!(
        net.resistors,
        vec![Resistor {
            from: "n1:1".to_owned(),
            to: "n1:2".to_owned(),
            resistance_ohm: 10.0,
            line: BODY_LINE + 7,
        }]
    );
}

#[test]
fn comments_blank_lines_and_crlf_are_ignored() {
    let text = "\u{feff}// leading comment\n\n*SPEF \"IEEE 1481-1999\" // version\r\n\
                /* a block comment\r\n across lines */\r\n*DESIGN \"top\"\r\n\
                *C_UNIT 1 FF\r\n*D_NET n1 /* inline */ 2.5\r\n*CONN\r\n*P n1 I *C 1 2 *L 0 0\r\n\
                *CAP\r\n1 n1:1 2.5 // ground\r\n*END\r\n";
    let spef = parse(text).expect("reads");
    assert_eq!(spef.header.version, "IEEE 1481-1999");
    let net = &spef.nets[0];
    assert_eq!(net.line, 8);
    assert_eq!(net.connections[0].line, 10);
    assert_close(net.summed_f.expect("distributed"), 2.5e-15, "capacitance");
    assert!(net.resistors.is_empty());
}

#[test]
fn quoted_names_keep_their_spaces() {
    let text = concat!(
        "*SPEF \"IEEE 1481-1999\"\n*DESIGN \"my top\"\n*C_UNIT 1 FF\n",
        "*D_NET \"a b\" 1\n*CONN\n*I \"u 1\" O\n*END\n",
    );
    let spef = parse(text).expect("reads");
    assert_eq!(spef.header.design, "my top");
    assert_eq!(spef.net("a b").expect("the net").connections[0].name, "u 1");
}

#[test]
fn mapped_names_resolve_with_suffixes_and_escapes() {
    let text = concat!(
        "*SPEF \"IEEE 1481-2009\"\n",
        "*DESIGN \"top\"\n",
        "*DIVIDER /\n",
        "*DELIMITER :\n",
        "*NAME_MAP\n",
        "*0 top\n",
        "*1 top/u1\n",
        "*2 top/block/u2\n",
        "*3 top/block/bus[7:0]\n",
        "4 n1\n",
        "5 top/u1:Z\n",
        "*D_NET *4 1\n",
        "*CONN\n",
        "*I *1:Z O\n",
        "*I *2:A I\n",
        "*P *3[7] I\n",
        "*CAP\n",
        "1 *4:1 0.25\n",
        "2 *4:1 *0/u3:A 0.25\n",
        "3 *4:2 0.5\n",
        "*RES\n",
        "1 *5 *4:1 5\n",
        "2 *4:1 *2:A 5\n",
        "*END\n",
        "*D_NET *3[7] 0\n",
        "*CONN\n",
        "*P *3[7] I\n",
        "*END\n",
        "*D_NET a\\/b\\\\c 2\n",
        "*END\n",
    );
    let spef = parse(text).expect("reads");
    let names: Vec<&str> = spef.nets.iter().map(|net| net.name.as_str()).collect();
    assert_eq!(names, ["n1", "top/block/bus[7:0][7]", "a/b\\c"]);
    let net = spef.net("n1").expect("n1");
    let pins: Vec<(&str, ConnectionKind, Direction)> = net
        .connections
        .iter()
        .map(|connection| {
            (
                connection.name.as_str(),
                connection.kind,
                connection.direction,
            )
        })
        .collect();
    assert_eq!(
        pins,
        [
            ("top/u1:Z", ConnectionKind::InstancePin, Direction::Output),
            (
                "top/block/u2:A",
                ConnectionKind::InstancePin,
                Direction::Input
            ),
            (
                "top/block/bus[7:0][7]",
                ConnectionKind::Port,
                Direction::Input
            ),
        ]
    );
    assert_eq!(
        (
            net.capacitors[0].node.as_str(),
            net.capacitors[2].node.as_str()
        ),
        ("n1:1", "n1:2")
    );
    assert_eq!(net.capacitors[1].other.as_deref(), Some("top/u3:A"));
    assert_eq!(
        (
            net.resistors[0].from.as_str(),
            net.resistors[0].to.as_str(),
            net.resistors[1].to.as_str()
        ),
        ("top/u1:Z", "n1:1", "top/block/u2:A")
    );
    assert_close(net.declared_total_f, 1e-12, "the declared total");
}

#[test]
fn a_mapped_name_resolves_after_a_divider_only_with_a_separator() {
    let text = concat!(
        "*SPEF \"IEEE 1481-1999\"\n*DESIGN \"top\"\n*DIVIDER .\n",
        "*NAME_MAP\n*1 u1\n*2 Z\n",
        "*D_NET top.*1.*2 1\n*CONN\n*I *1:*2 O\n*END\n",
    );
    let spef = parse(text).expect("reads");
    assert_eq!(spef.nets[0].name, "top.u1.Z");
    assert_eq!(spef.nets[0].connections[0].name, "u1:Z");

    for bad in ["top.*1y", "*1y"] {
        let text = format!("{text}*D_NET {bad} 1\n*END\n");
        assert_eq!(
            parse(&text).expect_err("a suffix without a separator"),
            Error::MalformedRecord {
                line: line_of(&text, &format!("*D_NET {bad}")),
                expected:
                    "a divider, delimiter, bus delimiter or escape after a name-map reference",
            }
        );
    }
    let text = format!("{text}*D_NET n*1 1\n*END\n");
    assert_eq!(
        parse(&text).expect("a star within a name is literal").nets[1].name,
        "n*1"
    );
}

#[test]
fn a_divider_before_a_star_opens_a_comment() {
    let text = format!("{HEADER}*D_NET top/*1 1\n*END\n");
    assert_eq!(
        parse(&text).expect_err("/* opens a comment"),
        Error::Unterminated { line: BODY_LINE }
    );
    let text = format!("{HEADER}*D_NET top/*1 1 */ 2\n*CONN\n*I u1:Z O\n*END\n");
    let net = one(&text);
    assert_eq!(net.name, "top");
    assert_close(net.declared_total_f, 2e-15, "the comment hid the reference");
}

#[test]
fn a_lumped_block_takes_its_declared_total() {
    let text = format!("{HEADER}*D_NET n1 4\n*CONN\n*I u1:Z O\n*I u2:A I\n*END\n");
    let net = one(&text);
    assert_eq!(net.summed_f, None);
    assert_close(net.wire_capacitance_f(), 4e-15, "wire");
    assert!(net.capacitors.is_empty() && net.resistors.is_empty());
    assert_eq!(net.connections.len(), 2);
    let text = format!("{HEADER}*D_NET n1 0\n*END\n");
    assert_eq!(one(&text).wire_capacitance_f(), 0.0);
}

#[test]
fn a_distributed_pair_counts_the_coupling_once_in_each_net() {
    let text = format!(
        "{HEADER}\
         *D_NET n1 2\n*CONN\n*I u1:Z O\n*I u2:A I\n*CAP\n1 n1:1 1.75\n2 n1:1 n2:1 0.25\n\
         *RES\n1 u1:Z n1:1 10\n2 n1:1 u2:A 10\n*END\n\
         *D_NET n2 1.5\n*CONN\n*I u2:Z O\n*I u3:A I\n*CAP\n1 n2:1 1.25\n2 n2:1 n1:1 0.25\n\
         *RES\n1 u2:Z n2:1 10\n2 n2:1 u3:A 10\n*END\n"
    );
    let spef = parse(&text).expect("reads");
    let n1 = spef.net("n1").expect("n1");
    let n2 = spef.net("n2").expect("n2");
    assert_close(n1.wire_capacitance_f(), 2e-15, "n1");
    assert_close(n2.wire_capacitance_f(), 1.5e-15, "n2");
    assert_close(n1.capacitors[1].capacitance_f, 0.25e-15, "coupling");
    assert_close(
        n2.capacitors[1].capacitance_f,
        0.25e-15,
        "mirrored coupling",
    );
    assert_eq!(n2.capacitors[1].other.as_deref(), Some("n1:1"));
    assert_close(n1.resistors[0].resistance_ohm, 10.0, "resistance");
    let total: f64 = spef.nets.iter().map(SpefNet::wire_capacitance_f).sum();
    assert_close(total, 3.5e-15, "the pair");
}

#[test]
fn a_declared_total_within_tolerance_accepts_and_beyond_it_fails() {
    let within = format!("{HEADER}*D_NET n1 1.3333\n*CAP\n1 n1:1 1.3333333\n*END\n");
    let net = one(&within);
    assert_close(
        net.wire_capacitance_f(),
        1.3333333e-15,
        "the records are the authority",
    );
    let half = format!("{HEADER}*D_NET n1 1.0\n*CAP\n1 n1:1 0.9995\n*END\n");
    assert_close(
        one(&half).wire_capacitance_f(),
        0.9995e-15,
        "half the tolerance",
    );
    let zero = format!("{HEADER}*D_NET n1 0\n*CAP\n1 n1:1 0\n*END\n");
    assert_eq!(one(&zero).wire_capacitance_f(), 0.0);

    let beyond = format!(
        "{HEADER}\
         *D_NET n1 2\n*CONN\n*I u1:Z O\n*CAP\n1 n1:1 1.75\n2 n1:1 n2:1 0.25\n\
         *RES\n1 u1:Z n1:1 10\n*END\n\
         *D_NET n2 1.9\n*CONN\n*I u2:Z O\n*CAP\n1 n2:1 1.25\n2 n2:1 n1:1 0.25\n*END\n"
    );
    fails(
        &beyond,
        "*D_NET n2",
        Error::CapacitanceTotalMismatch {
            line: line_of(&beyond, "*D_NET n2"),
            net: "n2".to_owned(),
            declared_f: 1.9 * 1e-15,
            summed_f: 1.25 * 1e-15 + 0.25 * 1e-15,
        },
    );
    let sum_overflow = format!(
        "{}*D_NET n1 1e308\n*CAP\n1 n1:1 1.5e308\n2 n1:2 1.5e308\n*END\n",
        HEADER.replace("*C_UNIT 1 FF\n", "*C_UNIT 1e12 PF\n")
    );
    fails(
        &sum_overflow,
        "*D_NET",
        Error::CapacitanceTotalMismatch {
            line: line_of(&sum_overflow, "*D_NET"),
            net: "n1".to_owned(),
            declared_f: 1e308,
            summed_f: f64::INFINITY,
        },
    );
}

#[test]
fn malformed_headers_fail_with_their_line() {
    assert_eq!(parse(""), Err(Error::MissingSpef { line: 1 }));
    assert_eq!(
        parse("*DESIGN \"top\"\n*D_NET n1 1\n*END\n"),
        Err(Error::MissingSpef { line: 1 })
    );
    assert_eq!(
        parse("// only a comment\n"),
        Err(Error::MissingSpef { line: 2 })
    );
    assert_eq!(
        parse("*SPEF \"IEEE 1481-1999\"\n"),
        Err(Error::MissingDesign { line: 2 })
    );

    let no_design = "*SPEF \"IEEE 1481-1999\"\n*C_UNIT 1 FF\n*D_NET n1 1\n*END\n";
    fails(no_design, "*D_NET", Error::MissingDesign { line: 3 });
    for no_version in [
        "*SPEF\n*DESIGN \"top\"\n",
        "*SPEF \"x\" \"y\"\n*DESIGN \"top\"\n",
    ] {
        fails(
            no_version,
            "*SPEF",
            Error::MalformedRecord {
                line: 1,
                expected: "one version string after *SPEF",
            },
        );
    }
    let no_total = format!("{HEADER}*D_NET n1\n*END\n");
    fails(
        &no_total,
        "*D_NET",
        Error::MalformedRecord {
            line: BODY_LINE,
            expected: "a net name and a total capacitance after *D_NET",
        },
    );
    let divider = HEADER.replace("*DIVIDER /\n", "*DIVIDER //\n") + BLOCK;
    fails(
        &divider,
        "*DIVIDER",
        Error::MalformedRecord {
            line: 3,
            expected: "one divider character after *DIVIDER",
        },
    );
    let bus = HEADER.replace("*BUS_DELIMITER [ ]", "*BUS_DELIMITER [ ] )") + BLOCK;
    fails(
        &bus,
        "*BUS_DELIMITER",
        Error::MalformedRecord {
            line: 5,
            expected: "two bus delimiter characters after *BUS_DELIMITER",
        },
    );
    let design = HEADER.replace("*DESIGN \"top\"\n", "*DESIGN top/x\n") + BLOCK;
    assert_eq!(parse(&design).expect("reads").header.design, "top/x");
}

#[test]
fn unit_declarations_are_checked() {
    let text = with_units("*C_UNIT 1 MF\n*R_UNIT 1 OHM\n");
    fails(
        &text,
        "*C_UNIT",
        Error::UnknownUnit {
            line: line_of(&text, "*C_UNIT"),
            text: "MF".to_owned(),
        },
    );
    let text = with_units("*T_UNIT 1 S\n");
    fails(
        &text,
        "*T_UNIT",
        Error::UnknownUnit {
            line: line_of(&text, "*T_UNIT"),
            text: "S".to_owned(),
        },
    );
    for multiplier in ["x", "0", "-1", "nan", "inf"] {
        let text = with_units(&format!("*C_UNIT {multiplier} FF\n"));
        fails(
            &text,
            "*C_UNIT",
            Error::InvalidNumber {
                line: line_of(&text, "*C_UNIT"),
                text: multiplier.to_owned(),
            },
        );
    }
    let text = with_units("*C_UNIT 1 FF\n*C_UNIT 1 PF\n");
    fails(
        &text,
        "*C_UNIT 1 PF",
        Error::DuplicateRecord {
            line: line_of(&text, "*C_UNIT 1 PF"),
            record: "*C_UNIT".to_owned(),
        },
    );
    let text = with_units("*UNITS CAP PF RES OHM\n*C_UNIT 1 FF\n");
    fails(
        &text,
        "*C_UNIT",
        Error::DuplicateRecord {
            line: line_of(&text, "*C_UNIT"),
            record: "*C_UNIT".to_owned(),
        },
    );
    let text = with_units("*UNITS TIME NS CAP PF TIME PS\n");
    fails(
        &text,
        "TIME PS",
        Error::DuplicateRecord {
            line: line_of(&text, "TIME PS"),
            record: "*T_UNIT".to_owned(),
        },
    );
    let text = with_units("*UNITS TIME NS CAP\n");
    fails(
        &text,
        "*UNITS",
        Error::MalformedRecord {
            line: line_of(&text, "*UNITS"),
            expected: "pairs of a quantity and a unit after *UNITS",
        },
    );
    let text = with_units("*UNITS TIME NS POWER MW\n");
    fails(
        &text,
        "POWER",
        Error::MalformedRecord {
            line: line_of(&text, "POWER"),
            expected: "a quantity TIME, CAP, RES or IND",
        },
    );
    let text = HEADER.replace("*DESIGN \"top\"\n", "*DESIGN \"top\"\n*DESIGN \"other\"\n") + BLOCK;
    fails(
        &text,
        "*DESIGN \"other\"",
        Error::DuplicateRecord {
            line: line_of(&text, "*DESIGN \"other\""),
            record: "*DESIGN".to_owned(),
        },
    );
}

#[test]
fn name_map_entries_are_checked() {
    let text = format!("{HEADER}*NAME_MAP\n*1 a\n*1 b\n*D_NET *1 1\n*END\n");
    fails(
        &text,
        "*1 b",
        Error::DuplicateNameMapIndex {
            line: line_of(&text, "*1 b"),
            index: 1,
        },
    );
    for entry in ["name a", "* a", "1", "1 ", "\"\" 1"] {
        let text = format!("{HEADER}*NAME_MAP\n{entry}\n");
        assert!(
            matches!(
                parse(&text),
                Err(Error::MalformedRecord { line, .. }) if line == BODY_LINE + 1
            ),
            "{entry:?}"
        );
    }
    let map = format!("{HEADER}*NAME_MAP\n*1 a\n*2 b\n");
    for (body, needle, index) in [
        ("*D_NET *3 1\n*END\n", "*D_NET", 3),
        ("*D_NET a 1\n*CONN\n*I *3:Z I\n*END\n", "*I", 3),
        ("*D_NET a 1\n*CAP\n1 a:1 *3 1\n*END\n", "1 a:1", 3),
        ("*D_NET a 1\n*RES\n1 a:1 *3 1\n*END\n", "1 a:1", 3),
        ("*R_NET *3 1\n*END\n", "*R_NET", 3),
    ] {
        let text = format!("{map}{body}");
        fails(
            &text,
            needle,
            Error::UnknownNameMapIndex {
                line: line_of(&text, needle),
                index,
            },
        );
    }
    for (body, needle) in [
        ("*D_NET *99999999999999999999999 1\n*END\n", "*D_NET"),
        ("*D_NET * 1\n*END\n", "*D_NET"),
    ] {
        let text = format!("{map}{body}");
        assert!(
            matches!(
                parse(&text),
                Err(Error::MalformedRecord { line, .. }) if line == line_of(&text, needle)
            ),
            "{body:?}"
        );
    }
}

#[test]
fn duplicate_resolved_net_names_fail() {
    for (map, first, second, name) in [
        ("", "a", "a", "a"),
        ("*NAME_MAP\n*1 a/b\n", "*1", "a\\/b", "a/b"),
        ("", "a\\/b", "a/b", "a/b"),
    ] {
        let text = format!("{HEADER}{map}*D_NET {first} 1\n*END\n*D_NET {second} 2\n*END\n");
        fails(
            &text,
            &format!("*D_NET {second} 2"),
            Error::DuplicateNet {
                line: line_of(&text, &format!("*D_NET {second} 2")),
                net: name.to_owned(),
            },
        );
    }
}

#[test]
fn invalid_values_fail_with_their_line() {
    for bad in ["abc", "-1", "nan", "inf", "1e999"] {
        let text =
            with_units("*C_UNIT 1 FF\n").replace("*D_NET n1 2.5", &format!("*D_NET n1 {bad}"));
        fails(
            &text,
            "*D_NET n1",
            Error::InvalidCapacitance {
                line: line_of(&text, "*D_NET n1"),
                text: bad.to_owned(),
            },
        );
        let text = with_units("*C_UNIT 1 FF\n").replace("1 n1:1 1.5", &format!("1 n1:1 {bad}"));
        fails(
            &text,
            "1 n1:1",
            Error::InvalidCapacitance {
                line: line_of(&text, "1 n1:1"),
                text: bad.to_owned(),
            },
        );
        let text =
            with_units("*R_UNIT 1 OHM\n").replace("1 n1:1 n1:2 10", &format!("1 n1:1 n1:2 {bad}"));
        fails(
            &text,
            "1 n1:1 n1:2",
            Error::InvalidResistance {
                line: line_of(&text, "1 n1:1 n1:2"),
                text: bad.to_owned(),
            },
        );
    }
}

#[test]
fn truncated_and_misplaced_records_fail_with_their_line() {
    let no_end = with_units("*C_UNIT 1 FF\n").replace("*END\n", "");
    fails(
        &no_end,
        "*D_NET",
        Error::UnterminatedNet {
            line: line_of(&no_end, "*D_NET"),
            net: "n1".to_owned(),
        },
    );
    let nested = with_units("*C_UNIT 1 FF\n").replace("*END\n", "*D_NET n2 1\n*END\n");
    fails(
        &nested,
        "*D_NET n2",
        Error::UnexpectedRecord {
            line: line_of(&nested, "*D_NET n2"),
            record: "*D_NET".to_owned(),
            expected: "a resistor record or *END",
        },
    );
    let bare_end = format!("{HEADER}*END\n");
    fails(
        &bare_end,
        "*END",
        Error::UnexpectedRecord {
            line: BODY_LINE,
            record: "*END".to_owned(),
            expected: "a net block or a design section",
        },
    );
    let unknown = format!("{HEADER}*BUDGET 1.0\n*D_NET n1 1\n*END\n");
    fails(
        &unknown,
        "*BUDGET",
        Error::UnknownRecord {
            line: BODY_LINE,
            record: "*BUDGET".to_owned(),
        },
    );
    let twice = format!("{HEADER}*D_NET n1 1\n*CONN\n*P n1 I\n*CONN\n*P n1 I\n*END\n");
    fails_at(
        &twice,
        BODY_LINE + 3,
        Error::UnexpectedRecord {
            line: BODY_LINE + 3,
            record: "*CONN".to_owned(),
            expected: "the sections in the order *CONN, *CAP, *RES, each once",
        },
    );
    let out_of_order = format!("{HEADER}*D_NET n1 1\n*RES\n1 n1:1 n1:2 1\n*CAP\n1 n1:1 1\n*END\n");
    fails(
        &out_of_order,
        "*CAP",
        Error::UnexpectedRecord {
            line: line_of(&out_of_order, "*CAP"),
            record: "*CAP".to_owned(),
            expected: "the sections in the order *CONN, *CAP, *RES, each once",
        },
    );
    let pin_outside = format!("{HEADER}*D_NET n1 1\n*CAP\n*I u1:Z O\n*END\n");
    fails(
        &pin_outside,
        "*I",
        Error::UnexpectedRecord {
            line: line_of(&pin_outside, "*I"),
            record: "*I".to_owned(),
            expected: "a capacitor record, *RES or *END",
        },
    );
    let record_outside = format!("{HEADER}*D_NET n1 1\n5 n1:1 1\n*END\n");
    fails(
        &record_outside,
        "5 n1:1",
        Error::UnexpectedRecord {
            line: line_of(&record_outside, "5 n1:1"),
            record: "5".to_owned(),
            expected: "*CONN, *CAP, *RES or *END",
        },
    );
    for (section, record, expected) in [
        ("*CAP\n", "1 n1:1\n", "one or two nodes and a capacitance"),
        (
            "*CAP\n",
            "1 a b c 1\n",
            "one or two nodes and a capacitance",
        ),
        ("*RES\n", "1 n1:1 1\n", "two nodes and a resistance"),
        ("*RES\n", "1 a b c 1\n", "two nodes and a resistance"),
        (
            "*CONN\n",
            "*I\n",
            "a pin name and a direction I, O or B after the connection keyword",
        ),
        (
            "*CONN\n",
            "*I u1:Z\n",
            "a pin name and a direction I, O or B after the connection keyword",
        ),
        ("*CONN\n", "*I u1:Z X\n", "a direction I, O or B"),
    ] {
        let text = format!("{HEADER}*D_NET n1 1\n{section}{record}*END\n");
        fails(
            &text,
            record.trim_end(),
            Error::MalformedRecord {
                line: line_of(&text, record.trim_end()),
                expected,
            },
        );
    }
    for (before, records, expected) in [
        (
            "*D_NET n1 1\n",
            "*CAP x\n",
            "no field after the section keyword",
        ),
        ("*D_NET n1 1\n", "*END n1\n", "no field after *END"),
        ("", "*NAME_MAP x\n", "no field after *NAME_MAP"),
    ] {
        let text = format!("{HEADER}{before}{records}");
        assert!(
            matches!(
                parse(&text),
                Err(Error::MalformedRecord { line, expected: found })
                    if line == line_of(&text, records.trim_end()) && found == expected
            ),
            "{records:?}"
        );
    }
    let unterminated_string = format!("{HEADER}*D_NET \"n1 1\n*END\n");
    fails(
        &unterminated_string,
        "*D_NET",
        Error::Unterminated {
            line: line_of(&unterminated_string, "*D_NET"),
        },
    );
    let unterminated_comment = format!("{HEADER}/* never closed\n*D_NET n1 1\n*END\n");
    fails(
        &unterminated_comment,
        "/*",
        Error::Unterminated {
            line: line_of(&unterminated_comment, "/*"),
        },
    );
}

#[test]
fn constructs_outside_the_subset_are_reported_and_skipped() {
    let text = format!(
        "{HEADER}\
         *PORTS\nin_a I\nin_b I\n\
         *POWER_NETS\nVDD VSS\n\
         *GROUND_NETS\nVSS\n\
         *PHYSICAL_PORTS\nin_a 1 2\n\
         *DEFINE\nAGGRESSOR 3\n\
         *PDEFINE\nLEFT 2\n\
         *NAME_MAP\n*9 n9\n\
         *D_NET n1 1\n*END\n\
         *R_NET *9 1\n*I u1:Z O\n*END\n\
         *D_PNET VDD 2\n*END\n\
         *R_PNET VSS 2\n*END\n\
         *D_NET n2 1\n*END\n"
    );
    let spef: Spef = parse(&text).expect("reads");
    let names: Vec<&str> = spef.nets.iter().map(|net| net.name.as_str()).collect();
    assert_eq!(names, ["n1", "n2"]);
    assert_eq!(spef.unsupported_omitted, 0);
    let lines: Vec<usize> = [
        "*PORTS",
        "*POWER_NETS",
        "*GROUND_NETS",
        "*PHYSICAL_PORTS",
        "*DEFINE",
        "*PDEFINE",
        "*R_NET",
        "*D_PNET",
        "*R_PNET",
    ]
    .iter()
    .map(|keyword| line_of(&text, keyword))
    .collect();
    assert_eq!(lines, [11, 14, 16, 18, 20, 22, 28, 31, 33]);
    let reported: Vec<(UnsupportedRecord, usize, Option<&str>)> = spef
        .unsupported
        .iter()
        .map(|item| (item.record, item.line, item.net.as_deref()))
        .collect();
    assert_eq!(
        reported,
        [
            (UnsupportedRecord::Ports, lines[0], None),
            (UnsupportedRecord::PowerNets, lines[1], None),
            (UnsupportedRecord::GroundNets, lines[2], None),
            (UnsupportedRecord::PhysicalPorts, lines[3], None),
            (UnsupportedRecord::Define, lines[4], None),
            (UnsupportedRecord::Pdefine, lines[5], None),
            (UnsupportedRecord::RNet, lines[6], Some("n9")),
            (UnsupportedRecord::DPnet, lines[7], Some("VDD")),
            (UnsupportedRecord::RPnet, lines[8], Some("VSS")),
        ]
    );
    assert_eq!(
        spef.unsupported[6].to_string(),
        format!("*R_NET block of net \"n9\" at line {}", lines[6])
    );
    assert_eq!(
        spef.unsupported[0].to_string(),
        format!("*PORTS section at line {}", lines[0])
    );
}

#[test]
fn unsupported_constructs_are_bounded() {
    let mut text = String::from(HEADER);
    for _ in 0..33 {
        text.push_str("*POWER_NETS\nVDD\n");
    }
    text.push_str("*D_NET n1 1\n*END\n");
    let spef = parse(&text).expect("reads");
    assert_eq!(spef.unsupported.len(), 32);
    assert_eq!(spef.unsupported_omitted, 1);
    assert_eq!(spef.nets.len(), 1);
}

#[test]
fn an_unsupported_block_without_end_fails() {
    let text = format!("{HEADER}*R_NET n9 1\n*I u1:Z O\n*D_NET n1 1\n*END\n");
    fails(
        &text,
        "*D_NET n1",
        Error::UnexpectedRecord {
            line: line_of(&text, "*D_NET n1"),
            record: "*D_NET".to_owned(),
            expected: "*END before the next block",
        },
    );
    let text = format!("{HEADER}*R_NET n9 1\n*I u1:Z O\n");
    fails(
        &text,
        "*R_NET",
        Error::UnterminatedNet {
            line: BODY_LINE,
            net: "n9".to_owned(),
        },
    );
    let text = format!("{HEADER}*R_NET\n");
    fails(
        &text,
        "*R_NET",
        Error::MalformedRecord {
            line: BODY_LINE,
            expected: "a net name after the block keyword",
        },
    );
    let text = format!("{HEADER}*POWER_NETS\n");
    assert_eq!(
        parse(&text).expect("reads").unsupported,
        vec![Unsupported {
            record: UnsupportedRecord::PowerNets,
            line: BODY_LINE,
            net: None,
        }]
    );
    let text = format!("{HEADER}*POWER_NETS VDD\n");
    assert!(matches!(
        parse(&text),
        Err(Error::MalformedRecord {
            line: BODY_LINE,
            ..
        })
    ));
}

#[test]
fn annotate_sets_matching_nets_and_reports_the_rest() {
    let text = format!(
        "{HEADER}\
         *D_NET n1 2\n*CONN\n*I u1:Z O\n*CAP\n1 n1:1 2\n*END\n\
         *D_NET n2 1.5\n*CONN\n*I u2:Z O\n*CAP\n1 n2:1 1.5\n*END\n\
         *D_NET n3 0.5\n*CONN\n*I u3:Z O\n*END\n\
         *D_NET ghost 9\n*END\n\
         *R_NET n9 1\n*END\n"
    );
    let spef = parse(&text).expect("reads");
    let mut design = netlist(&[
        ("n2", 0.0),
        ("extra", 7.0),
        ("n1", 0.0),
        ("in_a", 0.0),
        ("n9", 3.0),
        ("n3", 42.0),
    ]);
    let annotation = annotate(&spef, &mut design, usize::MAX);
    assert_wires(
        &design,
        &[
            ("n2", 1.5e-15),
            ("extra", 7e-15),
            ("n1", 2e-15),
            ("in_a", 0.0),
            ("n9", 3e-15),
            ("n3", 0.5e-15),
        ],
    );
    assert_eq!(annotation.annotated, 3);
    let (unannotated, spef_only) = listed(&annotation);
    assert_eq!(
        unannotated.iter().map(|(net, _)| *net).collect::<Vec<_>>(),
        ["extra", "in_a", "n9"]
    );
    assert_close(unannotated[0].1, 7e-15, "extra keeps its value");
    assert_close(unannotated[2].1, 3e-15, "n9 keeps its value");
    assert_eq!(spef_only, vec!["ghost"]);
    assert_eq!(
        (annotation.unannotated_total, annotation.spef_only_total),
        (3, 1)
    );
    assert_eq!(
        annotation.unannotated[0],
        Unannotated {
            net: "extra".to_owned(),
            wire_capacitance_f: 7.0 * 1e-15,
        }
    );
    assert_eq!(
        annotation.to_string(),
        format!(
            "annotated 3 nets; unannotated (3): extra ({} F kept), in_a (0 F kept), \
             n9 ({} F kept); in the file only (1): ghost",
            7.0 * 1e-15,
            3.0 * 1e-15
        )
    );
}

#[test]
fn annotate_bounds_its_lists_and_keeps_the_totals() {
    let text = format!("{HEADER}*D_NET b 1\n*END\n*D_NET d 1\n*END\n*D_NET f 1\n*END\n");
    let spef = parse(&text).expect("reads");
    let nets = [("c", 0.0), ("a", 0.0), ("b", 0.0), ("e", 0.0), ("d", 0.0)];
    let mut design = netlist(&nets);
    let annotation = annotate(&spef, &mut design, 1);
    assert_eq!(annotation.annotated, 2);
    assert_eq!(listed(&annotation), (vec![("a", 0.0)], vec!["f"]));
    assert_eq!(
        (annotation.unannotated_total, annotation.spef_only_total),
        (3, 1)
    );
    assert_eq!(
        annotation.to_string(),
        "annotated 2 nets; unannotated (3): a (0 F kept); in the file only (1): f"
    );

    let mut design = netlist(&nets);
    let annotation = annotate(&spef, &mut design, 0);
    assert_eq!(listed(&annotation), (vec![], vec![]));
    assert_eq!(annotation.annotated, 2);
    assert_eq!(
        (annotation.unannotated_total, annotation.spef_only_total),
        (3, 1)
    );
    assert_eq!(
        annotation.to_string(),
        "annotated 2 nets; unannotated (3): none listed; in the file only (1): none listed"
    );
    assert_wires(
        &design,
        &[
            ("c", 0.0),
            ("a", 0.0),
            ("b", 1e-15),
            ("e", 0.0),
            ("d", 1e-15),
        ],
    );
}

#[test]
fn annotate_reports_in_a_stable_order() {
    let forward = format!("{HEADER}*D_NET b 1\n*END\n*D_NET d 2\n*END\n*D_NET f 3\n*END\n");
    let backward = format!("{HEADER}*D_NET f 3\n*END\n*D_NET d 2\n*END\n*D_NET b 1\n*END\n");
    let forward = parse(&forward).expect("reads");
    let backward = parse(&backward).expect("reads");
    let mut left = netlist(&[("c", 0.0), ("a", 1.0), ("b", 0.0), ("e", 2.0), ("d", 0.0)]);
    let mut right = netlist(&[("d", 0.0), ("e", 2.0), ("b", 0.0), ("a", 1.0), ("c", 0.0)]);
    assert_eq!(
        annotate(&forward, &mut left, 2),
        annotate(&backward, &mut right, 2)
    );
    let again = annotate(&forward, &mut left, 2);
    let (unannotated, spef_only) = listed(&again);
    assert_eq!(
        unannotated.iter().map(|(net, _)| *net).collect::<Vec<_>>(),
        ["a", "c"]
    );
    assert_eq!(spef_only, vec!["f"]);
    assert_wires(
        &left,
        &[
            ("c", 0.0),
            ("a", 1e-15),
            ("b", 1e-15),
            ("e", 2e-15),
            ("d", 2e-15),
        ],
    );
    assert_wires(
        &right,
        &[
            ("d", 2e-15),
            ("e", 2e-15),
            ("b", 1e-15),
            ("a", 1e-15),
            ("c", 0.0),
        ],
    );
}

#[test]
fn every_error_displays_its_line() {
    let errors = [
        Error::MissingSpef { line: 1 },
        Error::MissingDesign { line: 2 },
        Error::UnknownRecord {
            line: 3,
            record: "*X".to_owned(),
        },
        Error::UnexpectedRecord {
            line: 4,
            record: "*END".to_owned(),
            expected: "a net block",
        },
        Error::MalformedRecord {
            line: 5,
            expected: "a field",
        },
        Error::DuplicateRecord {
            line: 6,
            record: "*DESIGN".to_owned(),
        },
        Error::Unterminated { line: 7 },
        Error::UnknownUnit {
            line: 8,
            text: "MF".to_owned(),
        },
        Error::InvalidNumber {
            line: 9,
            text: "x".to_owned(),
        },
        Error::InvalidCapacitance {
            line: 10,
            text: "-1".to_owned(),
        },
        Error::InvalidResistance {
            line: 11,
            text: "nan".to_owned(),
        },
        Error::UnknownNameMapIndex { line: 12, index: 3 },
        Error::DuplicateNameMapIndex { line: 13, index: 3 },
        Error::DuplicateNet {
            line: 14,
            net: "n1".to_owned(),
        },
        Error::CapacitanceTotalMismatch {
            line: 15,
            net: "n1".to_owned(),
            declared_f: 2e-15,
            summed_f: 1.5e-15,
        },
        Error::UnterminatedNet {
            line: 16,
            net: "n1".to_owned(),
        },
    ];
    for error in errors {
        let text = error.to_string();
        assert!(text.contains(&format!("line {}", error.line())), "{text}");
    }
    let error = Error::CapacitanceTotalMismatch {
        line: 15,
        net: "n1".to_owned(),
        declared_f: 2e-15,
        summed_f: 1.5e-15,
    };
    assert_eq!(
        error.to_string(),
        "net \"n1\" at line 15 declares 0.000000000000002 F where its records sum to \
         0.0000000000000015 F, beyond 0.001 relative"
    );
}
