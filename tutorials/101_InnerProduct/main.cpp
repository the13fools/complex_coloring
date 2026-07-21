// Welcome to a C++ File!  C++ has a bit of a learning curve, but that's ok
// At the top of a file, we "include" other tools

// These are from the "standard library", like reading stuff from file
// and basic math operations like sampling random numbers
#include <iostream>
#include <vector>
#include <cmath>
#include <random>

// See the website polyscope.run, we use this handy tool to visualize stuff
#include "polyscope/polyscope.h"
#include "polyscope/point_cloud.h"

// Eigen is a linear algebra library.  Useful, but not super user friendly.
#include <Eigen/Core>
#include <Eigen/Eigenvalues>


// Now for a bit of setup and helper function stuff that can be scrolled past
//***************************************************************************

// Matrices for 2D and 3D modes
Eigen::Matrix2d M2;
Eigen::Matrix3d M3;

// UI States
int mode = 0; // 0 for 2D, 1 for 3D
int matrix_type = 0; // 0 for Symmetric, 1 for Generic
int num_points = 500;

// Helper to get random points on unit sphere
std::vector<Eigen::Vector3d> getFibonacciSphere(int n) {
    std::vector<Eigen::Vector3d> points;
    double phi = M_PI * (3. - std::sqrt(5.));  // golden angle in radians
    for (int i = 0; i < n; i++) {
        double y = 1 - (i / double(n - 1)) * 2; // y goes from 1 to -1
        double radius = std::sqrt(1 - y * y); // radius at y
        double theta = phi * i; // golden angle increment
        double x = std::cos(theta) * radius;
        double z = std::sin(theta) * radius;
        points.push_back(Eigen::Vector3d(x, y, z));
    }
    return points;
}

//***************************************************************************
// The main plotting code 

void generateAndPlotPoints() {
    std::vector<Eigen::Vector3d> points_3d;
    std::vector<double> inner_products;

    if (mode == 0) {
        // 2D Unit Circle
        for (int i = 0; i < num_points; ++i) {
            double theta = 2.0 * M_PI * i / num_points;
            Eigen::Vector2d v(std::cos(theta), std::sin(theta));

            double energy = v.transpose() * M2 * v;

            Eigen::Vector2d rescaled_v = v * std::abs(energy);
            points_3d.push_back(Eigen::Vector3d(rescaled_v.x(), rescaled_v.y(), 0.0));
            inner_products.push_back(energy);
        }
    } else {
        // 3D Unit Sphere
        auto sphere_points = getFibonacciSphere(num_points);
        for (const auto& v : sphere_points) {
            double energy = v.transpose() * M3 * v;

            Eigen::Vector3d rescaled_v = v * std::abs(energy);
            points_3d.push_back(rescaled_v);
            inner_products.push_back(energy);
        }
    }

    auto* ps_cloud = polyscope::registerPointCloud("Rescaled Points", points_3d);
    ps_cloud->addScalarQuantity("Inner Product (Energy)", inner_products)
            ->setEnabled(true);
    ps_cloud->setPointRadius(0.015);
}


//***************************************************************************
// Defining the user interface with buttons and stuff
void myCallback() {
    bool changed = false;

    ImGui::Text("Visualization Mode");
    if (ImGui::Combo("Dimension", &mode, "2D Unit Circle\0 3D Unit Sphere\0\0")) changed = true;
    if (ImGui::SliderInt("Num Samples", &num_points, 10, 5000)) changed = true;

    ImGui::Separator();
    
    ImGui::Text("Matrix Type");
    if (ImGui::RadioButton("Symmetric", &matrix_type, 0)) changed = true;
    ImGui::SameLine();
    if (ImGui::RadioButton("Generic", &matrix_type, 1)) changed = true;
    
    ImGui::Separator();
    
    if (mode == 0) {
        ImGui::Text("Matrix M (2x2)");
        float m00 = M2(0,0); float m01 = M2(0,1);
        float m10 = M2(1,0); float m11 = M2(1,1);
        
        if (ImGui::SliderFloat("M(0,0)", &m00, -2.0f, 2.0f)) changed = true;
        if (ImGui::SliderFloat("M(0,1)", &m01, -2.0f, 2.0f)) changed = true;
        
        if (matrix_type == 0) {
            m10 = m01; // Force symmetry
            ImGui::Text("M(1,0) = %.3f (Symmetric)", m10);
        } else {
            if (ImGui::SliderFloat("M(1,0)", &m10, -2.0f, 2.0f)) changed = true;
        }
        
        if (ImGui::SliderFloat("M(1,1)", &m11, -2.0f, 2.0f)) changed = true;
        
        if (changed) {
            M2(0,0) = m00; M2(0,1) = m01;
            M2(1,0) = m10; M2(1,1) = m11;
        }
    } else {
        ImGui::Text("Matrix M (3x3)");
        float m00 = M3(0,0); float m01 = M3(0,1); float m02 = M3(0,2);
        float m10 = M3(1,0); float m11 = M3(1,1); float m12 = M3(1,2);
        float m20 = M3(2,0); float m21 = M3(2,1); float m22 = M3(2,2);
        
        if (ImGui::SliderFloat("M(0,0)", &m00, -2.0f, 2.0f)) changed = true;
        if (ImGui::SliderFloat("M(0,1)", &m01, -2.0f, 2.0f)) changed = true;
        if (ImGui::SliderFloat("M(0,2)", &m02, -2.0f, 2.0f)) changed = true;
        
        if (matrix_type == 0) {
            m10 = m01; m20 = m02;
            ImGui::Text("M(1,0) = %.3f (Symmetric)", m10);
        } else {
            if (ImGui::SliderFloat("M(1,0)", &m10, -2.0f, 2.0f)) changed = true;
        }
        
        if (ImGui::SliderFloat("M(1,1)", &m11, -2.0f, 2.0f)) changed = true;
        if (ImGui::SliderFloat("M(1,2)", &m12, -2.0f, 2.0f)) changed = true;
        
        if (matrix_type == 0) {
            m21 = m12;
            ImGui::Text("M(2,0) = %.3f (Symmetric)", m20);
            ImGui::Text("M(2,1) = %.3f (Symmetric)", m21);
        } else {
            if (ImGui::SliderFloat("M(2,0)", &m20, -2.0f, 2.0f)) changed = true;
            if (ImGui::SliderFloat("M(2,1)", &m21, -2.0f, 2.0f)) changed = true;
        }
        
        if (ImGui::SliderFloat("M(2,2)", &m22, -2.0f, 2.0f)) changed = true;

        if (changed) {
            M3(0,0) = m00; M3(0,1) = m01; M3(0,2) = m02;
            M3(1,0) = m10; M3(1,1) = m11; M3(1,2) = m12;
            M3(2,0) = m20; M3(2,1) = m21; M3(2,2) = m22;
        }
    }
    
    if (changed) {
        generateAndPlotPoints();
    }
}

// Program initialization, this gets called first! 
int main() {
    polyscope::init();

    M2 << 2.0, 0.0, 
          0.0, 0.5;

    M3 << 2.0, 0.0, 0.0,
          0.0, 1.0, 0.0,
          0.0, 0.0, 0.5;

    generateAndPlotPoints();

    polyscope::state::userCallback = myCallback;
    polyscope::show();

    return 0;
}
