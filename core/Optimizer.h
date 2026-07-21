#pragma once

#include <TinyAD/ScalarFunction.hh>
#include <Eigen/SparseCholesky>
#include <iostream>

namespace core {

class Optimizer {
public:
    // Takes a Newton step on a given TinyAD scalar function, updating the variables `x`.
    // Returns the current energy.
    template <typename Func>
    static double NewtonStep(Func& func, Eigen::VectorXd& x) {
        // Evaluate energy, gradient, and hessian
        auto [energy, gradient, hessian] = func.eval_with_hessian_proj(x);

        // Solve H * d = -g for the descent direction d using sparse Cholesky LDLT
        Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;
        solver.compute(hessian);
        if (solver.info() != Eigen::Success) {
            std::cerr << "LDLT factorization failed! (Is the Hessian positive definite?)" << std::endl;
            return energy;
        }

        Eigen::VectorXd direction = solver.solve(-gradient);
        if (solver.info() != Eigen::Success) {
            std::cerr << "LDLT solve failed!" << std::endl;
            return energy;
        }

        // Take a step
        double step_size = 1.0;
        x += step_size * direction;

        return energy;
    }
};

} // namespace core
