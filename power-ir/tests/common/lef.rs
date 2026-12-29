//! The two-layer technology and load cell the `psm` comparisons give OpenROAD.

/// `net` is the supply pin of the `load` cell and `use_` its DEF use. The
/// resistances are in ohms per square and, for the via, ohms.
pub fn lef(
    net: &str,
    use_: &str,
    dbu: i64,
    m1_ohm_sq: f64,
    via_ohm: f64,
    m2_ohm_sq: f64,
) -> String {
    format!(
        "VERSION 5.8 ;\n\
         BUSBITCHARS \"[]\" ;\n\
         DIVIDERCHAR \"/\" ;\n\
         UNITS\n DATABASE MICRONS {dbu} ;\nEND UNITS\n\
         LAYER M1\n TYPE ROUTING ;\n DIRECTION HORIZONTAL ;\n PITCH 0.2 ;\n WIDTH 0.1 ;\n RESISTANCE RPERSQ {m1_ohm_sq} ;\nEND M1\n\
         LAYER V1\n TYPE CUT ;\n RESISTANCE {via_ohm} ;\nEND V1\n\
         LAYER M2\n TYPE ROUTING ;\n DIRECTION VERTICAL ;\n PITCH 0.2 ;\n WIDTH 0.1 ;\n RESISTANCE RPERSQ {m2_ohm_sq} ;\nEND M2\n\
         VIA via12 DEFAULT\n \
         LAYER M1 ;\n  RECT -0.5 -0.5 0.5 0.5 ;\n \
         LAYER V1 ;\n  RECT -0.05 -0.05 0.05 0.05 ;\n \
         LAYER M2 ;\n  RECT -0.5 -0.5 0.5 0.5 ;\n\
         END via12\n\
         SITE core\n CLASS CORE ;\n SIZE 1 BY 1 ;\nEND core\n\
         MACRO load\n CLASS CORE ;\n ORIGIN 0 0 ;\n SIZE 1 BY 1 ;\n SITE core ;\n \
         PIN {net}\n  DIRECTION INOUT ;\n  USE {use_} ;\n  PORT\n   LAYER M1 ;\n   RECT 0.4 0.4 0.6 0.6 ;\n  END\n END {net}\n\
         END load\n\
         END LIBRARY\n"
    )
}
