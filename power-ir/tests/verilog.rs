//! The structural Verilog reader, alone and with the SPEF and activity
//! annotators.

use std::collections::BTreeMap;

use power_ir::liberty::{Boundary, Direction, Library};
use power_ir::power::{analyze, Activity, Net, PinRole, Summary};
use power_ir::verilog::{read, Design, Error, ErrorKind, Options, PgBinding};
use power_ir::{spef, wavequery};
use serde_json::{json, Value};

const LIBERTY: &str = r#"library (cells) {
  capacitive_load_unit (1, ff) ;
  leakage_power_unit : "1nW" ;
  cell (bufx) {
    cell_leakage_power : 1.0 ;
    pin (A) { direction : input ; capacitance : 2.0 ; }
    pin (Y) { direction : output ; }
  }
  cell (odd) {
    cell_leakage_power : 1.0 ;
    pin (IO) { direction : inout ; }
    pin (INT) { direction : internal ; }
    pin (NONE) { capacitance : 1.0 ; }
    pin (TWICE) { direction : input ; direction : output ; }
    bus (D) { pin (D[0]) { direction : input ; } }
  }
}
"#;

const OPTIONS: Options = Options {
    supply_v: 1.0,
    default_activity: Activity::Aggregate {
        toggles_per_s: 7e6,
        static_probability: 0.5,
    },
    slew_s: 2e-11,
    wire_capacitance_f: 3e-15,
};

fn library() -> Library {
    Library::parse(LIBERTY).unwrap()
}

fn design(src: &str) -> Design {
    read(src, &library(), &OPTIONS).unwrap_or_else(|error| panic!("{error}\n{src}"))
}

fn names(design: &Design) -> Vec<&str> {
    design
        .netlist
        .nets
        .iter()
        .map(|net| net.name.as_str())
        .collect()
}

fn net<'a>(design: &'a Design, name: &str) -> &'a Net {
    design
        .netlist
        .nets
        .iter()
        .find(|net| net.name == name)
        .unwrap_or_else(|| panic!("no net {name}"))
}

/// The net of each connection, as `instance.pin`.
fn connections(design: &Design) -> BTreeMap<String, &str> {
    design
        .netlist
        .instances
        .iter()
        .flat_map(|instance| {
            instance.pins.iter().map(move |connection| {
                (
                    format!("{}.{}", instance.name, connection.pin),
                    connection.net.as_str(),
                )
            })
        })
        .collect()
}

#[test]
fn reads_vectors_selects_concatenations_and_implicit_nets() {
    let design = design(
        "`timescale 1ns/1ps\n\
         /* a block */ module top (a, up, y);\n\
           input [3:2] a; // descending\n\
           input [0:1] up;\n\
           output [3:0] y;\n\
           wire [3:2] a;\n\
           wire [3:0] w;\n\
           assign w[3:0] = { a, up[0:1] };\n\
           assign { y[3], y[2:0] } = w;\n\
           bufx u0 (.A(w[2]), .Y(n)), u1 (.A(n), .Y());\n\
         endmodule\n",
    );
    assert_eq!(design.module, "top");
    assert_eq!(
        names(&design),
        ["a[3]", "a[2]", "up[0]", "up[1]", "n"]
            .into_iter()
            .collect::<Vec<_>>()
            .as_slice(),
    );
    // Ports take the name of their node; `a[..]` sorts before `y[..]`.
    let aliases: Vec<_> = design
        .aliases
        .iter()
        .map(|(alias, name)| (alias.as_str(), name.as_str()))
        .collect();
    assert_eq!(
        aliases,
        [
            ("w[0]", "up[1]"),
            ("w[1]", "up[0]"),
            ("w[2]", "a[2]"),
            ("w[3]", "a[3]"),
            ("y[0]", "up[1]"),
            ("y[1]", "up[0]"),
            ("y[2]", "a[2]"),
            ("y[3]", "a[3]"),
        ]
    );
    assert_eq!(
        connections(&design),
        BTreeMap::from([
            ("u0.A".into(), "a[2]"),
            ("u0.Y".into(), "n"),
            ("u1.A".into(), "n"),
        ])
    );
    let roles: Vec<_> = design.netlist.instances[0]
        .pins
        .iter()
        .map(|c| c.role)
        .collect();
    assert_eq!(roles, [PinRole::Receiver, PinRole::Driver]);
    assert_eq!(design.netlist.supply_v, OPTIONS.supply_v);
    assert_eq!(design.netlist.default_activity, OPTIONS.default_activity);
    for net in &design.netlist.nets {
        assert_eq!(net.slew_s, OPTIONS.slew_s);
        assert_eq!(net.wire_capacitance_f, OPTIONS.wire_capacitance_f);
        assert_eq!(net.activity, None);
    }
}

#[test]
fn constant_nets_never_take_the_default_activity() {
    let design = design(
        "module top (y);\n\
           output [1:0] y;\n\
           wire low, high, also_high;\n\
           assign low = 1'b0;\n\
           assign high = 1'b1;\n\
           assign also_high = high;\n\
           assign y = 2'b10;\n\
           bufx u0 (.A(low)), u1 (.A(also_high)), u2 (.A(1'b0)), u3 (.A(1'h1));\n\
         endmodule\n",
    );
    // `also_high` sorts before `high`.
    for (name, probability) in [
        ("low", 0.0),
        ("also_high", 1.0),
        ("y[1]", 1.0),
        ("y[0]", 0.0),
        ("1'b0", 0.0),
        ("1'b1", 1.0),
    ] {
        let activity = net(&design, name).activity.expect("an explicit activity");
        assert_eq!(activity.toggles_per_s(), 0.0, "{name}");
        assert_eq!(activity.static_probability(), probability, "{name}");
    }
    assert_eq!(connections(&design)["u1.A"], "also_high");
    assert_eq!(connections(&design)["u2.A"], "1'b0");
    analyze(&library(), &design.netlist, Boundary::Clamp).unwrap();
}

#[test]
fn defects_are_errors_at_a_line_and_column() {
    fn at(line: usize, column: usize, kind: ErrorKind) -> Error {
        Error { line, column, kind }
    }
    let odd_pin = |pin: &str| ErrorKind::PinDirection {
        cell: "odd".into(),
        pin: pin.into(),
    };
    let unknown_pin = |pin: &str| ErrorKind::UnknownPin {
        cell: "odd".into(),
        pin: pin.into(),
    };
    // Each body starts at line 3, column 1.
    let cases = [
        (
            "nope u (.A(a));",
            at(3, 1, ErrorKind::UnknownCell("nope".into())),
        ),
        ("odd u (.Q(a));", at(3, 9, unknown_pin("Q"))),
        ("odd u (.Q());", at(3, 9, unknown_pin("Q"))),
        ("odd u (.\\D[0] (a));", at(3, 9, unknown_pin("D[0]"))),
        ("odd u (.IO(a));", at(3, 9, odd_pin("IO"))),
        ("odd u (.INT(a));", at(3, 9, odd_pin("INT"))),
        ("odd u (.NONE(a));", at(3, 9, odd_pin("NONE"))),
        ("odd u (.TWICE(a));", at(3, 9, odd_pin("TWICE"))),
        (
            "bufx u (.A(a), .A(a));",
            at(
                3,
                17,
                ErrorKind::DuplicatePin {
                    instance: "u".into(),
                    pin: "A".into(),
                },
            ),
        ),
        (
            "wire [1:0] w; bufx u (.A(w));",
            at(
                3,
                24,
                ErrorKind::WidthMismatch {
                    expected: 1,
                    found: 2,
                },
            ),
        ),
        (
            "wire [1:0] w; assign w = a;",
            at(
                3,
                15,
                ErrorKind::WidthMismatch {
                    expected: 2,
                    found: 1,
                },
            ),
        ),
        (
            "wire w; assign w = 1'bx;",
            at(3, 20, ErrorKind::UnknownConstant),
        ),
        (
            "wire w; assign w = q;",
            at(3, 20, ErrorKind::UndeclaredNet("q".into())),
        ),
        (
            "bufx u (.A(q[0]));",
            at(3, 12, ErrorKind::UndeclaredNet("q".into())),
        ),
        (
            "bufx u (.A(a[0]));",
            at(3, 12, ErrorKind::InvalidSelect("a".into())),
        ),
        (
            "wire [1:0] w; bufx u (.A(w[2]));",
            at(3, 26, ErrorKind::InvalidSelect("w".into())),
        ),
        (
            "wire [1:0] w, v; assign w[0:1] = v;",
            at(3, 25, ErrorKind::InvalidSelect("w".into())),
        ),
        (
            "wire [0:0] w; wire \\w[0] ;",
            at(3, 20, ErrorKind::NameCollision("w[0]".into())),
        ),
        (
            "wire [0:0] w; bufx u (.A(\\w[0] ));",
            at(3, 26, ErrorKind::NameCollision("w[0]".into())),
        ),
        (
            "wire \\1'b0 ; bufx u (.A(1'b0));",
            at(3, 23, ErrorKind::NameCollision("1'b0".into())),
        ),
        (
            "assign a = y;",
            at(3, 1, ErrorKind::AssignedInput("a".into())),
        ),
        (
            "bufx u (.Y(a));",
            at(3, 10, ErrorKind::DrivenInput("a".into())),
        ),
        (
            "wire w; assign w = 1'b0, w = 1'b1;",
            at(3, 9, ErrorKind::ConflictingConstants("w".into())),
        ),
        (
            "assign y = 1'b0; bufx u (.Y(y));",
            at(3, 27, ErrorKind::DrivenConstant("y".into())),
        ),
        (
            "bufx u (.Y(1'b0));",
            at(3, 10, ErrorKind::DrivenConstant("1'b0".into())),
        ),
        ("wire [99999999:0] w;", at(3, 19, ErrorKind::TooManyNetBits)),
    ];
    for (body, expected) in cases {
        let src = format!("module top (a, y);\ninput a; output y;\n{body}\nendmodule\n");
        assert_eq!(read(&src, &library(), &OPTIONS), Err(expected), "{body}");
    }
}

#[test]
fn unsupported_constructs_are_refused_not_skipped() {
    for (body, column) in [
        ("always @(a) y = a;", 1),
        ("(* keep *) bufx u (.A(a));", 1),
        ("bufx u (a, y);", 9),
        ("bufx #(1) u (.A(a));", 6),
        ("reg r;", 1),
        ("supply0 gnd;", 1),
        ("wire w = a;", 8),
        ("assign y = ~a;", 12),
        ("assign y = {2{a}};", 14),
    ] {
        let src = format!("module top (a, y);\ninput a; output y;\n{body}\nendmodule\n");
        let error = read(&src, &library(), &OPTIONS).expect_err(body);
        assert!(
            matches!(error.kind, ErrorKind::Syntax(_)),
            "{body}: {error}"
        );
        assert_eq!((error.line, error.column), (3, column), "{body}: {error}");
    }
    let error = read(
        "module a; endmodule\nmodule b; endmodule\n",
        &library(),
        &OPTIONS,
    )
    .unwrap_err();
    assert_eq!(
        error.to_string(),
        "2:8: more than one module; flatten the design first"
    );
}

#[test]
fn the_library_keeps_pin_directions() {
    let library = library();
    let directions: Vec<_> = library.cells[1].pins.iter().map(|p| p.direction).collect();
    assert_eq!(
        directions,
        [
            Some(Direction::Inout),
            Some(Direction::Internal),
            None,
            None
        ]
    );
}

fn activity_json(signals: &[(&str, u64)]) -> String {
    let signals: Vec<Value> = signals
        .iter()
        .enumerate()
        .map(|(index, &(name, edges))| {
            json!({"index": index, "name": name, "width": 1, "bits": [{
                "bit": 0, "rising": edges, "falling": edges,
                "dwell_ticks": {"0": 75, "1": 25, "x": 0, "z": 0},
            }]})
        })
        .collect();
    json!({
        "format": "vcd", "timescale": {"magnitude": 1, "unit": "ns"},
        "start": 0, "end": 100, "seconds": 100.0 * 1e-9,
        "truncated": false, "signals": signals,
    })
    .to_string()
}

fn spef_text(nets: &[(&str, f64)]) -> String {
    let mut text = String::from("*SPEF \"IEEE 1481-1999\"\n*DESIGN \"top\"\n*C_UNIT 1 FF\n");
    for (name, total) in nets {
        text.push_str(&format!("*D_NET {name} {total}\n*END\n"));
    }
    text
}

fn measured(edges: f64) -> Activity {
    Activity::Edges {
        rise_per_s: edges / (100.0 * 1e-9),
        fall_per_s: edges / (100.0 * 1e-9),
        static_probability: 0.25,
    }
}

#[test]
fn verilog_spef_and_activity_run_together() {
    let mut design = design(
        "module top (in, data, out);\n\
           input in; input [1:0] data; output out;\n\
           wire \\u1/n ;\n\
           bufx \\u1/g (.A(in), .Y(\\u1/n ));\n\
           bufx u2 (.A(\\u1/n ), .Y(out));\n\
           bufx u3 (.A(data[1]));\n\
         endmodule\n",
    );
    let parasitics = spef::parse(&spef_text(&[
        ("in", 1.0),
        ("data\\[0\\]", 2.0),
        ("data\\[1\\]", 4.0),
        ("u1\\/n", 5.0),
        ("out", 6.0),
    ]))
    .unwrap();
    let report = spef::annotate(&parasitics, &mut design.netlist, 8);
    assert_eq!((report.annotated, report.spef_only_total), (5, 0));
    assert_eq!(net(&design, "u1/n").wire_capacitance_f, 5.0 * 1e-15);
    assert_eq!(net(&design, "data[1]").wire_capacitance_f, 4.0 * 1e-15);

    let mut json: Value = serde_json::from_str(&activity_json(&[
        ("tb.dut.in", 2),
        ("tb.dut.out", 3),
        (r"tb.dut.\u1/n", 4),
    ]))
    .unwrap();
    let mut bus: Value = serde_json::from_str(&activity_json(&[("tb.dut.data[1:0]", 1)])).unwrap();
    let signal = &mut bus["signals"][0];
    signal["index"] = json!(3);
    signal["width"] = json!(2);
    let mut high = signal["bits"][0].clone();
    high["bit"] = json!(1);
    high["rising"] = json!(5);
    high["falling"] = json!(5);
    signal["bits"].as_array_mut().unwrap().push(high);
    json["signals"].as_array_mut().unwrap().push(signal.clone());

    let mut options = wavequery::Options {
        scope: Some(wavequery::Scope::UnambiguousPath("tb.dut")),
        ..Default::default()
    };
    options.signal_map.insert(r"tb.dut.\u1/n", &["u1/n"]);
    let report = wavequery::annotate(&json.to_string(), &mut design.netlist, &options).unwrap();
    assert_eq!((report.annotated, report.unmatched.total), (5, 0));
    assert_eq!(net(&design, "u1/n").activity, Some(measured(4.0)));
    assert_eq!(net(&design, "data[1]").activity, Some(measured(5.0)));

    let power = analyze(&library(), &design.netlist, Boundary::Clamp).unwrap();
    // 0.5 * (5 fF wire + 2 fF pin) * (1 V)^2 * 8e7 toggles/s.
    let switching = power.instance("u1/g").unwrap().power.switching_w;
    assert!((switching - 0.5 * 7e-15 * 8e7).abs() < 1e-18, "{switching}");
}

#[test]
fn data_under_an_alias_is_reported_as_unmatched() {
    let mut design = design(
        "module top (in, out);\n\
           input in; output out; wire n;\n\
           bufx u0 (.A(in), .Y(n));\n\
           assign out = n;\n\
           bufx u1 (.A(n));\n\
         endmodule\n",
    );
    assert_eq!(names(&design), ["in", "out"]);
    assert_eq!(design.aliases, BTreeMap::from([("n".into(), "out".into())]));
    assert_eq!(connections(&design)["u0.Y"], "out");
    assert_eq!(connections(&design)["u1.A"], "out");

    let parasitics = spef::parse(&spef_text(&[("n", 9.0)])).unwrap();
    let report = spef::annotate(&parasitics, &mut design.netlist, 8);
    assert_eq!(report.spef_only, ["n"]);
    assert_eq!(report.annotated, 0);
    let parasitics = spef::parse(&spef_text(&[("out", 9.0)])).unwrap();
    assert_eq!(
        spef::annotate(&parasitics, &mut design.netlist, 8).annotated,
        1
    );

    let options = wavequery::Options::default();
    let json = activity_json(&[("n", 2)]);
    let report = wavequery::annotate(&json, &mut design.netlist, &options).unwrap();
    assert_eq!(
        (report.annotated, report.unmatched.items),
        (0, vec!["n".to_owned()])
    );

    // The alias map says where an alias signal belongs.
    let mut options = wavequery::Options::default();
    let target = [design.aliases["n"].clone()];
    let target: Vec<&str> = target.iter().map(String::as_str).collect();
    options.signal_map.insert("n", &target);
    wavequery::annotate(&json, &mut design.netlist, &options).unwrap();
    assert_eq!(net(&design, "out").activity, Some(measured(2.0)));
}

#[test]
fn escaped_names_against_both_annotators() {
    // The identifier, the net name, the SPEF spelling, and whether activity
    // written without the backslash is matched without a `signal_map`.
    for (escaped, name, in_spef, bare_matches) in [
        ("\\a/b ", "a/b", "a\\/b", false),
        ("\\a.b ", "a.b", "a.b", true),
        ("\\r[3] ", "r[3]", "r\\[3\\]", true),
    ] {
        let mut design = design(&format!(
            "module top; wire {escaped}; bufx u (.A({escaped})); endmodule"
        ));
        assert_eq!(names(&design), [name]);

        let parasitics = spef::parse(&spef_text(&[(in_spef, 9.0)])).unwrap();
        let report = spef::annotate(&parasitics, &mut design.netlist, 8);
        assert_eq!((report.annotated, report.spef_only_total), (1, 0), "{name}");

        let mut options = wavequery::Options::default();
        let bare = activity_json(&[(name, 1)]);
        let report = wavequery::annotate(&bare, &mut design.netlist, &options).unwrap();
        assert_eq!(report.annotated, usize::from(bare_matches), "{name}");
        assert_eq!(report.unmatched.total, usize::from(!bare_matches), "{name}");

        let kept = format!("\\{name}");
        let json = activity_json(&[(&kept, 2)]);
        let before = design.netlist.clone();
        assert!(matches!(
            wavequery::annotate(&json, &mut design.netlist, &options),
            Err(wavequery::Error::AmbiguousName(_))
        ));
        assert_eq!(design.netlist, before);

        let target = [name];
        options.signal_map.insert(&kept, &target);
        let report = wavequery::annotate(&json, &mut design.netlist, &options).unwrap();
        assert_eq!(report.annotated, 1, "{name}");
        assert_eq!(net(&design, name).activity, Some(measured(2.0)));
    }
}

const PG_LIBERTY: &str = r#"library (powered) {
  capacitive_load_unit (1, ff) ;
  leakage_power_unit : "1nW" ;
  cell (bufx) {
    cell_leakage_power : 1.0 ;
    pg_pin (VDD) { pg_type : primary_power ; }
    pg_pin (VSS) { pg_type : primary_ground ; }
    pg_pin (VPB) { pg_type : nwell ; }
    pin (A) { direction : input ; capacitance : 2.0 ; }
    pin (Y) {
      direction : output ;
      internal_power () {
        related_pin : "A" ; related_pg_pin : VDD ;
        rise_power (scalar) { values ("1.0") ; }
        fall_power (scalar) { values ("1.0") ; }
      }
    }
  }
}
"#;

fn powered(src: &str) -> Result<Design, Error> {
    read(src, &Library::parse(PG_LIBERTY).unwrap(), &OPTIONS)
}

fn bindings(list: &[(&str, &str, &str)]) -> Vec<PgBinding> {
    list.iter()
        .map(|&(instance, pin, net)| PgBinding {
            instance: instance.into(),
            pin: pin.into(),
            net: net.into(),
        })
        .collect()
}

const POWERED: &str = "module top (in, out, VDD, VSS, aux);
input in; output out; inout VDD, VSS; inout [0:0] aux;
wire n, gnd, a_rail, z_rail, b_rail;
assign gnd = VSS;
assign z_rail = a_rail;
assign a_rail = b_rail;
bufx u0 (.A(in), .Y(n), .VDD(VDD), .VPB(VDD), .VSS(gnd));
bufx u1 (.A(n), .Y(out), .VDD(aux[0]), .VPB(z_rail), .VSS(VSS));
bufx u2 (.A(n), .VDD(), .VSS(implicit_rail));
endmodule
";

#[test]
fn binds_power_and_ground_pins_to_rails() {
    let design = powered(POWERED).unwrap();
    assert_eq!(
        design.pg_bindings,
        bindings(&[
            ("u0", "VDD", "VDD"),
            ("u0", "VPB", "VDD"),
            ("u0", "VSS", "VSS"),
            ("u1", "VDD", "aux[0]"),
            ("u1", "VPB", "a_rail"),
            ("u1", "VSS", "VSS"),
            ("u2", "VSS", "implicit_rail"),
        ])
    );
    assert_eq!(powered(POWERED).unwrap(), design);
    assert_eq!(names(&design), ["in", "out", "n"]);
    assert!(design.aliases.is_empty());
    let pins: Vec<_> = connections(&design).into_keys().collect();
    assert_eq!(pins, ["u0.A", "u0.Y", "u1.A", "u1.Y", "u2.A"]);
}

#[test]
fn power_pins_do_not_change_the_signal_analysis() {
    let with = powered(POWERED).unwrap();
    let without = powered(
        "module top (in, out);
         input in; output out; wire n;
         bufx u0 (.A(in), .Y(n));
         bufx u1 (.A(n), .Y(out));
         bufx u2 (.A(n));
         endmodule
",
    )
    .unwrap();
    assert!(without.pg_bindings.is_empty());
    assert_eq!(with.netlist, without.netlist);

    let library = Library::parse(PG_LIBERTY).unwrap();
    let json = |design: &Design| {
        let report = analyze(&library, &design.netlist, Boundary::Clamp).unwrap();
        assert!(report.total.switching_w > 0.0);
        assert!(report.total.internal_w > 0.0);
        assert!(report.total.leakage_w > 0.0);
        Summary::new(&report, 2).unwrap().to_string()
    };
    assert_eq!(json(&with), json(&without));
}

#[test]
fn defective_power_connections_are_errors() {
    let conflict = |instance: &str, pin: &str, net: &str| ErrorKind::SignalPgConflict {
        instance: instance.into(),
        pin: pin.into(),
        net: net.into(),
    };
    // Each body starts at line 3, column 1.
    let cases = [
        (
            "wire [1:0] v; bufx u (.VDD(v));",
            (3, 24),
            ErrorKind::WidthMismatch {
                expected: 1,
                found: 2,
            },
        ),
        (
            "bufx u (.A(a), .VDD(a));",
            (3, 17),
            conflict("u", "VDD", "a"),
        ),
        ("bufx u (.VDD(a), .A(a));", (3, 19), conflict("u", "A", "a")),
        (
            "wire r, s; assign s = r; bufx u (.VDD(r)); bufx v (.A(s));",
            (3, 53),
            conflict("v", "A", "r"),
        ),
        (
            "wire r, s; assign s = r; bufx u (.Y(s)); bufx v (.VSS(r));",
            (3, 51),
            conflict("v", "VSS", "r"),
        ),
        (
            "bufx u (.VDD(1'b1));",
            (3, 10),
            ErrorKind::ConstantPgPin {
                instance: "u".into(),
                pin: "VDD".into(),
            },
        ),
        (
            "bufx u (.VDD(a), .VDD(a));",
            (3, 19),
            ErrorKind::DuplicatePin {
                instance: "u".into(),
                pin: "VDD".into(),
            },
        ),
        (
            "bufx u (.VDD(), .VDD(a));",
            (3, 18),
            ErrorKind::DuplicatePin {
                instance: "u".into(),
                pin: "VDD".into(),
            },
        ),
        (
            "bufx u (.VCC(a));",
            (3, 10),
            ErrorKind::UnknownPin {
                cell: "bufx".into(),
                pin: "VCC".into(),
            },
        ),
    ];
    for (body, (line, column), kind) in cases {
        let src = format!("module top (a, y);\ninput a; output y;\n{body}\nendmodule\n");
        assert_eq!(powered(&src), Err(Error { line, column, kind }), "{body}");
    }
}
