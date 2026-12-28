//! Sparse assembly of the free-node conductance system and its iterative solve.
//!
//! Ideal pads are eliminated as fixed boundary conditions, which keeps the
//! reduced matrix symmetric positive definite. It is stored in compressed
//! sparse row form and solved with a Jacobi-preconditioned conjugate gradient
//! (Hestenes and Stiefel, 1952). When the recurrence residual meets the
//! tolerance or the iteration budget expires, the solver recomputes the true
//! residual `i - G v` and uses it to decide convergence.
//!
//! [`stamp`] and [`solve_correction`] are the pieces the transient solve in
//! [`super::transient`] reuses for its companion-model systems, which have
//! the same symmetric positive-definite form and a right-hand side that
//! changes with every stage.

use super::{
    by_magnitude, reproducible_sum, Branch, CurrentTap, DcSolution, Model, Pad, SolveError,
    SolveOptions,
};

/// A square matrix in compressed sparse row form, columns sorted within a row.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Csr {
    row_ptr: Vec<usize>,
    col_idx: Vec<usize>,
    values: Vec<f64>,
}

impl Csr {
    /// Builds the matrix from unsorted rows, summing entries that share a
    /// column in magnitude order. Parallel branches then give bit-identical
    /// coefficients regardless of insertion order.
    pub(crate) fn from_rows(mut rows: Vec<Vec<(usize, f64)>>) -> Self {
        let mut row_ptr = Vec::with_capacity(rows.len() + 1);
        let mut col_idx = Vec::new();
        let mut values = Vec::new();
        row_ptr.push(0);
        for row in &mut rows {
            row.sort_unstable_by(|(col_a, a), (col_b, b)| {
                col_a.cmp(col_b).then_with(|| by_magnitude(a, b))
            });
            let start = col_idx.len();
            for &(col, value) in row.iter() {
                let same_column = col_idx.len() > start && col_idx.last() == Some(&col);
                match values.last_mut() {
                    Some(last) if same_column => *last += value,
                    _ => {
                        col_idx.push(col);
                        values.push(value);
                    }
                }
            }
            row_ptr.push(col_idx.len());
        }
        Self {
            row_ptr,
            col_idx,
            values,
        }
    }

    pub(crate) fn rows(&self) -> usize {
        self.row_ptr.len() - 1
    }

    pub(crate) fn row(&self, row: usize) -> impl Iterator<Item = (usize, f64)> + '_ {
        let (start, end) = (self.row_ptr[row], self.row_ptr[row + 1]);
        self.col_idx[start..end]
            .iter()
            .zip(&self.values[start..end])
            .map(|(&col, &value)| (col, value))
    }

    pub(crate) fn matvec(&self, x: &[f64]) -> Vec<f64> {
        (0..self.rows())
            .map(|row| self.row(row).map(|(col, value)| value * x[col]).sum())
            .collect()
    }

    /// Whether each entry of `residual` is within the rounding error of
    /// evaluating `rhs - A x` in its row. Judging rows separately keeps a
    /// stiff row from excusing the error of a weak one.
    fn at_rounding(&self, rhs: &[f64], x: &[f64], residual: &[f64]) -> bool {
        (0..self.rows()).all(|row| {
            let (terms, magnitude) = self
                .row(row)
                .fold((1.0, rhs[row].abs()), |(terms, sum), (col, value)| {
                    (terms + 1.0, sum + (value * x[col]).abs())
                });
            residual[row].abs() <= terms * f64::EPSILON * magnitude
        })
    }

    fn residual(&self, rhs: &[f64], x: &[f64]) -> Vec<f64> {
        let mut residual = self.matvec(x);
        for (value, &source) in residual.iter_mut().zip(rhs) {
            *value = source - *value;
        }
        residual
    }
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

fn is_finite(v: &[f64]) -> bool {
    v.iter().copied().all(f64::is_finite)
}

/// Euclidean norm, scaled by the largest entry so squares neither overflow nor
/// underflow.
fn norm2(v: &[f64]) -> f64 {
    let scale = v.iter().fold(0.0_f64, |m, x| m.max(x.abs()));
    if v.iter().any(|x| x.is_nan()) {
        return f64::NAN;
    }
    if scale == 0.0 || !scale.is_finite() {
        return scale;
    }
    scale * v.iter().map(|x| (*x / scale).powi(2)).sum::<f64>().sqrt()
}

/// The reduced system over the nodes without an ideal pad.
pub(crate) struct FreeNodeSystem {
    /// Model node index of each unknown, in row order.
    pub(crate) free_nodes: Vec<usize>,
    matrix: Csr,
    rhs: Vec<f64>,
    diagonal: Vec<f64>,
}

impl FreeNodeSystem {
    /// Assembles `G v = i` for the free nodes of `model`, where `fixed` holds
    /// each node's ideal-pad voltage.
    pub(crate) fn assemble(model: &Model, fixed: &[Option<f64>]) -> Result<Self, SolveError> {
        let mut row_of: Vec<Option<usize>> = vec![None; fixed.len()];
        let mut free_nodes = Vec::new();
        for (node, volts) in fixed.iter().enumerate() {
            if volts.is_none() {
                row_of[node] = Some(free_nodes.len());
                free_nodes.push(node);
            }
        }
        let unknowns = free_nodes.len();
        let mut rows: Vec<Vec<(usize, f64)>> = vec![Vec::new(); unknowns];
        let mut rhs_terms = vec![Vec::new(); unknowns];

        for branch in model.branches() {
            let Branch { a, b, .. } = *branch;
            for (from, to) in [(a.index(), b.index()), (b.index(), a.index())] {
                let Some(row) = row_of[from] else {
                    continue;
                };
                let g = 1.0 / branch.resistance;
                rows[row].push((row, g));
                match (fixed[to], row_of[to]) {
                    (Some(volts), _) => rhs_terms[row].push(g * volts),
                    (None, Some(col)) => rows[row].push((col, -g)),
                    // A node without a fixed voltage always owns a row.
                    (None, None) => {}
                }
            }
        }
        for pad in model.pads() {
            if let Pad::Thevenin {
                node,
                volts,
                resistance,
            } = *pad
            {
                if let Some(row) = row_of[node.index()] {
                    let g = 1.0 / resistance;
                    rows[row].push((row, g));
                    rhs_terms[row].push(g * volts);
                }
            }
        }
        for CurrentTap { node, current } in model.current_taps() {
            if let Some(row) = row_of[node.index()] {
                rhs_terms[row].push(-current);
            }
        }

        Self::from_rows(free_nodes, rows, rhs_terms)
    }

    /// Builds the reduced system from matrix columns in local row order and
    /// the corresponding model node indices.
    pub(super) fn from_rows(
        free_nodes: Vec<usize>,
        rows: Vec<Vec<(usize, f64)>>,
        rhs_terms: Vec<Vec<f64>>,
    ) -> Result<Self, SolveError> {
        debug_assert_eq!(rows.len(), free_nodes.len());
        debug_assert_eq!(rhs_terms.len(), free_nodes.len());
        let (matrix, rhs, diagonal) = stamp(rows, rhs_terms)?;
        Ok(Self {
            free_nodes,
            matrix,
            rhs,
            diagonal,
        })
    }

    /// Solve a correction equation on the same free-node matrix. The caller
    /// supplies the scaled nodal KCL residuals in row order.
    pub(super) fn correction(&mut self, residual: Vec<f64>) -> Result<Vec<f64>, SolveError> {
        debug_assert_eq!(self.free_nodes.len(), residual.len());
        self.rhs = residual;
        let options = SolveOptions::default();
        Ok(self
            .solve(options.tolerance, options.max_iterations)?
            .solution)
    }

    /// Solves the system with Jacobi-preconditioned conjugate gradient from a
    /// zero initial guess. Returns the unknowns in row order with the true
    /// residual norm and the right-hand-side norm.
    fn solve(&self, tolerance: f64, max_iterations: usize) -> Result<Converged, SolveError> {
        conjugate_gradient(
            &self.matrix,
            &self.rhs,
            &self.diagonal,
            tolerance,
            max_iterations,
            false,
        )
    }
}

/// Turns the assembled equations of a free-node system into its matrix, its
/// right-hand side and the Jacobi diagonal the solver needs.
///
/// Entries of a row that share a column are summed, each right-hand side is
/// the exact sum of its terms rounded once, and every row must have a finite
/// positive diagonal and finite coefficients and source.
pub(crate) fn stamp(
    rows: Vec<Vec<(usize, f64)>>,
    rhs_terms: Vec<Vec<f64>>,
) -> Result<(Csr, Vec<f64>, Vec<f64>), SolveError> {
    let matrix = Csr::from_rows(rows);
    let rhs: Vec<_> = rhs_terms
        .into_iter()
        .map(|terms| reproducible_sum(&terms))
        .collect();
    let mut diagonal = Vec::with_capacity(rhs.len());
    for (row, &source) in rhs.iter().enumerate() {
        let conductance = matrix
            .row(row)
            .find(|(col, _)| *col == row)
            .map_or(0.0, |(_, value)| value);
        if !(conductance.is_finite() && conductance > 0.0 && source.is_finite())
            || matrix.row(row).any(|(_, value)| !value.is_finite())
        {
            return Err(SolveError::DegenerateSystem { row });
        }
        diagonal.push(conductance);
    }
    Ok((matrix, rhs, diagonal))
}

/// Jacobi-preconditioned conjugate gradient from a zero initial guess over a
/// symmetric positive-definite matrix. Returns the unknowns in row order with
/// the true residual norm and the right-hand-side norm. With `accept_rounding`
/// a solution whose every residual is at rounding level also converges.
fn conjugate_gradient(
    matrix: &Csr,
    rhs: &[f64],
    diagonal: &[f64],
    tolerance: f64,
    max_iterations: usize,
    accept_rounding: bool,
) -> Result<Converged, SolveError> {
    let n = matrix.rows();
    let rhs_norm = norm2(rhs);
    let threshold = tolerance * rhs_norm;
    let breakdown = |iteration| SolveError::NumericalBreakdown { iteration };

    let mut x = vec![0.0; n];
    let mut r = rhs.to_vec();
    let mut z = vec![0.0; n];
    let mut p = vec![0.0; n];
    let mut iterations = 0;
    let mut rz = 0.0;
    // No previous search direction to combine with: at the start and after
    // a restart from the true residual.
    let mut fresh = true;

    loop {
        let at_limit = iterations == max_iterations;
        if at_limit || (is_finite(&r) && norm2(&r) <= threshold) {
            let true_r = matrix.residual(rhs, &x);
            let true_norm = norm2(&true_r);
            if !is_finite(&true_r) || !true_norm.is_finite() {
                return Err(breakdown(iterations));
            }
            if true_norm <= threshold || (accept_rounding && matrix.at_rounding(rhs, &x, &true_r)) {
                return Ok(Converged {
                    solution: x,
                    iterations,
                    residual_norm: true_norm,
                    rhs_norm,
                });
            }
            if at_limit {
                return Err(SolveError::NotConverged {
                    iterations,
                    residual_norm: true_norm,
                    rhs_norm,
                    tolerance,
                });
            }
            r = true_r;
            fresh = true;
        }

        for i in 0..n {
            z[i] = r[i] / diagonal[i];
        }
        let rz_new = dot(&r, &z);
        if !(rz_new.is_finite() && rz_new >= 0.0) {
            return Err(breakdown(iterations + 1));
        }
        let beta = if fresh { 0.0 } else { rz_new / rz };
        for i in 0..n {
            p[i] = z[i] + beta * p[i];
        }
        rz = rz_new;
        fresh = false;

        let ap = matrix.matvec(&p);
        let pap = dot(&p, &ap);
        if !(pap.is_finite() && pap > 0.0) {
            return Err(breakdown(iterations + 1));
        }
        let alpha = rz_new / pap;
        for i in 0..n {
            x[i] += alpha * p[i];
            r[i] -= alpha * ap[i];
        }
        if !is_finite(&x) || !is_finite(&r) {
            return Err(breakdown(iterations + 1));
        }
        iterations += 1;
    }
}

/// Transient corrections may decay through hundreds of orders of magnitude.
/// In Jacobi CG the first inner product is sum(b_i² / diagonal_i). Choose
/// current units that put its largest term near one. Scaling by a power of
/// two is exact throughout the normal range and leaves the matrix unchanged.
pub(super) fn solve_correction(
    matrix: &Csr,
    rhs: &[f64],
    diagonal: &[f64],
    options: &SolveOptions,
) -> Result<Converged, SolveError> {
    let largest = rhs
        .iter()
        .zip(diagonal)
        .map(|(b, d)| b.abs() / d.sqrt())
        .fold(0.0_f64, f64::max);
    let exponent = largest.clamp(f64::MIN_POSITIVE, f64::MAX).to_bits() >> 52;
    let scale = f64::from_bits(exponent << 52);
    let scaled_rhs: Vec<_> = rhs.iter().map(|b| b / scale).collect();
    let result = conjugate_gradient(
        matrix,
        &scaled_rhs,
        diagonal,
        options.tolerance,
        options.max_iterations,
        true,
    );
    match result {
        Ok(mut solved) => {
            for x in &mut solved.solution {
                *x *= scale;
            }
            // A subnormal voltage correction rounds on return to volts.
            // Charge accounting uses the residual of that rounded correction.
            solved.residual_norm = norm2(&matrix.residual(rhs, &solved.solution));
            solved.rhs_norm = norm2(rhs);
            if !solved.residual_norm.is_finite() || !solved.rhs_norm.is_finite() {
                return Err(SolveError::NumericalBreakdown {
                    iteration: solved.iterations,
                });
            }
            Ok(solved)
        }
        Err(SolveError::NotConverged {
            iterations,
            residual_norm,
            tolerance,
            ..
        }) => Err(SolveError::NotConverged {
            iterations,
            residual_norm: residual_norm * scale,
            rhs_norm: norm2(rhs),
            tolerance,
        }),
        Err(error) => Err(error),
    }
}

/// The outcome of a converged conjugate-gradient solve.
pub(crate) struct Converged {
    /// The unknowns, in row order.
    pub(crate) solution: Vec<f64>,
    /// Iterations performed.
    pub(crate) iterations: usize,
    /// True residual `||b - A x||_2`.
    pub(crate) residual_norm: f64,
    /// `||b||_2`.
    pub(crate) rhs_norm: f64,
}

pub(crate) fn solve(
    model: &Model,
    fixed: &[Option<f64>],
    options: &SolveOptions,
) -> Result<DcSolution, SolveError> {
    let system = FreeNodeSystem::assemble(model, fixed)?;
    let converged = system.solve(options.tolerance, options.max_iterations)?;

    let mut voltages: Vec<_> = model
        .node_ids
        .iter()
        .zip(fixed)
        .map(|(&id, volts)| (id, volts.unwrap_or_default()))
        .collect();
    for (row, &node) in system.free_nodes.iter().enumerate() {
        voltages[node].1 = converged.solution[row];
    }
    Ok(DcSolution {
        voltages,
        iterations: converged.iterations,
        residual_norm: converged.residual_norm,
        rhs_norm: converged.rhs_norm,
        tolerance: options.tolerance,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pdn::{NodeId, SolveOptions};

    fn fixed_of(model: &Model) -> Vec<Option<f64>> {
        model.validate().expect("test model is valid")
    }

    fn system_of(model: &Model) -> FreeNodeSystem {
        FreeNodeSystem::assemble(model, &fixed_of(model)).expect("test system is finite")
    }

    #[test]
    fn reordered_parallel_branches_and_pads_assemble_identically() {
        let assemble = |resistances: [f64; 3]| {
            let mut model = Model::new();
            let pad = model.add_node("pad");
            let x = model.add_node("x");
            let y = model.add_node("y");
            model.add_ideal_pad(pad, 1.0);
            for resistance in resistances {
                model.add_segment(pad, x, resistance);
                model.add_via(x, y, resistance);
                model.add_thevenin_pad(y, 1.0, resistance);
            }
            system_of(&model)
        };
        let resistances = [10.0, 5.0, 1.0 / 0.3];
        let forward = assemble(resistances);
        let mut reversed = resistances;
        reversed.reverse();
        let backward = assemble(reversed);
        assert_eq!(forward.matrix, backward.matrix);
        assert_eq!(forward.rhs, backward.rhs);
    }

    #[test]
    fn csr_sums_parallel_branches_and_stays_symmetric() {
        // Two parallel 2 ohm segments and a 4 ohm via between x and y, plus a
        // 1 ohm segment to an ideal pad: 0.25 + 0.5 + 0.5 siemens on (x, y).
        let mut model = Model::new();
        let pad = model.add_node("pad");
        let x = model.add_node("x");
        let y = model.add_node("y");
        model.add_ideal_pad(pad, 1.0);
        model.add_segment(pad, x, 1.0);
        model.add_segment(x, y, 2.0);
        model.add_via(x, y, 4.0);
        model.add_segment(x, y, 2.0);

        let system = system_of(&model);
        assert_eq!(system.matrix.rows(), 2);
        assert_eq!(system.diagonal, vec![2.25, 1.25]);
        let row_x: Vec<(usize, f64)> = system.matrix.row(0).collect();
        let row_y: Vec<(usize, f64)> = system.matrix.row(1).collect();
        assert_eq!(row_x, vec![(0, 2.25), (1, -1.25)]);
        assert_eq!(row_y, vec![(0, -1.25), (1, 1.25)]);
        assert_eq!(row_x[1].1.to_bits(), row_y[0].1.to_bits());
        assert_eq!(system.rhs, vec![1.0, 0.0]);
    }

    #[test]
    fn csr_keeps_repeated_columns_apart_across_empty_rows() {
        let matrix = Csr::from_rows(vec![vec![(1, 2.0)], vec![], vec![(1, 3.0)]]);
        assert_eq!(matrix.row_ptr, vec![0, 1, 1, 2]);
        assert_eq!(matrix.col_idx, vec![1, 1]);
        assert_eq!(matrix.values, vec![2.0, 3.0]);
        assert_eq!(matrix.rows(), 3);
    }

    #[test]
    fn true_residual_is_below_tolerance_on_a_dirichlet_laplacian() {
        // A 40-node chain held at 0 V at both ends, every interior node
        // injecting 1 A: -v[k-1] + 2 v[k] - v[k+1] = 1.
        let nodes = 40;
        let mut model = Model::new();
        let rail: Vec<NodeId> = (0..nodes)
            .map(|k| model.add_node(format!("n{k}")))
            .collect();
        model.add_ideal_pad(rail[0], 0.0);
        model.add_ideal_pad(rail[nodes - 1], 0.0);
        for pair in rail.windows(2) {
            model.add_segment(pair[0], pair[1], 1.0);
        }
        for &node in &rail[1..nodes - 1] {
            model.add_current_sink(node, -1.0);
        }
        let system = system_of(&model);
        let options = SolveOptions::default();
        let converged = system
            .solve(options.tolerance, options.max_iterations)
            .unwrap();
        assert_eq!(converged.solution.len(), nodes - 2);
        assert!(converged.residual_norm <= options.tolerance * converged.rhs_norm);

        let products = system.matrix.matvec(&converged.solution);
        for (k, &product) in products.iter().enumerate().take(nodes - 2) {
            let residual = system.rhs[k] - product;
            assert!(residual.abs() <= 1e-11, "row {k}: residual {residual}");
            // Closed form of the loaded chain: v[k] = k (n - 1 - k) / 2.
            let (position, expected) = (k + 1, ((k + 1) * (nodes - k - 2)) as f64 / 2.0);
            let volts = converged.solution[k];
            assert!(
                (volts - expected).abs() <= 1e-8,
                "node {position}: {volts} V, expected {expected} V"
            );
        }
    }
}
