#include <iostream>
#include <vector>
#include <random>
#include <complex>
#include <string>

#include "polyscope/polyscope.h"
#include "polyscope/curve_network.h"
#include "polyscope/point_cloud.h"

#include <Eigen/Core>

#include "Graph.h"
#include "ColorUtils.h"
#include "tinyexpr/tinyexpr.h"

// ----------------------------------------------------------------------
// State Variables
// ----------------------------------------------------------------------

core::Graph my_graph;

// The representative vector field represented as an array of unit complex numbers.
std::vector<std::complex<double>> vertex_base_field;

int rosy_degree = 4;

// Persistent UI State
float edge_thickness = 0.004f;
bool show_rep_vector = true;
bool show_power_vector = false;
bool show_rosy_field = false;
bool show_discrete_point_cloud = false;

int edge_shading_mode = 0; // 0 = Rep Phase, 1 = Power Diff Norm, 2 = Custom Expr
char custom_distance_expr[256] = "a*c + b*d";
int last_te_err = 0;

// ----------------------------------------------------------------------
// Field Generation
// ----------------------------------------------------------------------

void reset_field_random() {
    std::mt19937 gen(std::random_device{}());
    std::uniform_real_distribution<double> dist(-M_PI, M_PI);

    for (int i = 0; i < my_graph.num_vertices; ++i) {
        vertex_base_field[i] = std::polar(1.0, dist(gen));
    }
}

void reset_field_deterministic() {
    for (int i = 0; i < my_graph.num_vertices; ++i) {
        // Shift grid center to (0,0) assuming it's roughly 0 to 1
        double x = my_graph.vertex_positions[i].x() - 0.5;
        double y = my_graph.vertex_positions[i].y() - 0.5;
        
        // Vortex/Saddle field
        std::complex<double> z(x, -y);
        if (std::abs(z) < 1e-6) z = 1.0;
        vertex_base_field[i] = z / std::abs(z);
    }
}

// ----------------------------------------------------------------------
// Student Code Fallback
// ----------------------------------------------------------------------

// STUDENTS: Modify this function to test custom distance metrics!
// This is used if the UI text box fails to compile your mathematical expression.
// v1 = [a, b]
// v2 = [c, d]
double student_custom_distance(double a, double b, double c, double d) {
    // Example: L2 norm squared between the two representative vectors
    return (a - c) * (a - c) + (b - d) * (b - d);
}

// ----------------------------------------------------------------------
// Visualization
// ----------------------------------------------------------------------

void draw_graph() {
    auto* ps_net = polyscope::registerCurveNetwork("My Graph", 
                                                   my_graph.vertex_positions, 
                                                   my_graph.edges);
    ps_net->setRadius(edge_thickness);
    ps_net->removeAllQuantities();

    int num_v = my_graph.num_vertices;
    int num_e = my_graph.edges.size();

    // 1. Vector Quantities
    std::vector<Eigen::Vector3d> rep_vectors(num_v);
    for (int i = 0; i < num_v; ++i) {
        rep_vectors[i] = Eigen::Vector3d(vertex_base_field[i].real(), vertex_base_field[i].imag(), 0.0);
    }
    ps_net->addNodeVectorQuantity("Representative Vector", rep_vectors)
          ->setVectorRadius(0.005)->setVectorLengthScale(0.4, false)
          ->setVectorColor(glm::vec3(0.0, 0.0, 0.0))
          ->setEnabled(show_rep_vector);

    std::vector<Eigen::Vector3d> power_vectors(num_v);
    for (int i = 0; i < num_v; ++i) {
        std::complex<double> z_N = std::pow(vertex_base_field[i], rosy_degree);
        power_vectors[i] = Eigen::Vector3d(z_N.real(), z_N.imag(), 0.0);
    }
    ps_net->addNodeVectorQuantity("Power Vector (z^N)", power_vectors)
          ->setVectorRadius(0.005)->setVectorLengthScale(0.4, false)
          ->setVectorColor(glm::vec3(0.0, 0.0, 0.8))
          ->setEnabled(show_power_vector);

    glm::vec3 branch_colors[8] = {
        glm::vec3(0.8, 0.2, 0.2), glm::vec3(0.2, 0.8, 0.2), glm::vec3(0.2, 0.2, 0.8), glm::vec3(0.8, 0.8, 0.2),
        glm::vec3(0.2, 0.8, 0.8), glm::vec3(0.8, 0.2, 0.8), glm::vec3(0.8, 0.5, 0.2), glm::vec3(0.5, 0.5, 0.5)
    };

    for (int k = 0; k < rosy_degree; ++k) {
        std::vector<Eigen::Vector3d> branch_vecs(num_v);
        std::complex<double> rot = std::polar(1.0, k * 2.0 * M_PI / rosy_degree);
        for (int i = 0; i < num_v; ++i) {
            std::complex<double> branch = vertex_base_field[i] * rot;
            branch_vecs[i] = Eigen::Vector3d(branch.real(), branch.imag(), 0.0);
        }
        ps_net->addNodeVectorQuantity("RoSy Branch " + std::to_string(k), branch_vecs)
              ->setVectorRadius(0.005)->setVectorLengthScale(0.4, false)
              ->setVectorColor(branch_colors[k % 8])
              ->setEnabled(show_rosy_field);
    }

    // 2. Node Shading: Normalized representative vector (z) as HSV scalar texture
    std::vector<Eigen::Vector2d> rep_2d_y_axis(num_v);
    for (int i = 0; i < num_v; ++i) {
        rep_2d_y_axis[i] = Eigen::Vector2d(vertex_base_field[i].imag(), vertex_base_field[i].real());
    }
    std::vector<Eigen::Vector3d> node_colors = core::ColorUtils::PhasesToColors(rep_2d_y_axis);
    ps_net->addNodeColorQuantity("Rep. Vector HSV", node_colors)->setEnabled(true);

    // 3. Edge Shading Logic
    if (edge_shading_mode == 0) {
        // Linearly interpolate RGB colors
        std::vector<Eigen::Vector3d> edge_colors(num_e);
        for (int e = 0; e < num_e; ++e) {
            edge_colors[e] = 0.5 * (node_colors[my_graph.edges[e][0]] + node_colors[my_graph.edges[e][1]]);
        }
        ps_net->addEdgeColorQuantity("Edge Interpolated HSV", edge_colors)->setEnabled(true);
    } else if (edge_shading_mode == 1) {
        // Power Vector Diff L2 Norm
        std::vector<double> edge_diffs(num_e);
        for (int e = 0; e < num_e; ++e) {
            int i = my_graph.edges[e][0];
            int j = my_graph.edges[e][1];
            std::complex<double> z_i_N = std::pow(vertex_base_field[i], rosy_degree);
            std::complex<double> z_j_N = std::pow(vertex_base_field[j], rosy_degree);
            edge_diffs[e] = std::abs(z_i_N - z_j_N);
        }
        ps_net->addEdgeScalarQuantity("Power Diff Norm", edge_diffs)->setEnabled(true);
    } else if (edge_shading_mode == 2) {
        // Custom Expression Parser
        double a=0, b=0, c=0, d=0;
        te_variable vars[] = {{"a", &a}, {"b", &b}, {"c", &c}, {"d", &d}};
        
        te_expr *expr = te_compile(custom_distance_expr, vars, 4, &last_te_err);
        std::vector<double> custom_vals(num_e, 0.0);
        
        for (int e = 0; e < num_e; ++e) {
            int i = my_graph.edges[e][0];
            int j = my_graph.edges[e][1];
            a = vertex_base_field[i].real();
            b = vertex_base_field[i].imag();
            c = vertex_base_field[j].real();
            d = vertex_base_field[j].imag();
            
            if (expr) {
                custom_vals[e] = te_eval(expr);
            } else {
                custom_vals[e] = student_custom_distance(a, b, c, d);
            }
        }
        if (expr) te_free(expr);
        ps_net->addEdgeScalarQuantity("Custom Expression", custom_vals)->setEnabled(true);
    }

    // 4. Point Cloud Over Nodes (Discrete Colors)
    if (show_discrete_point_cloud) {
        auto* ps_cloud = polyscope::registerPointCloud2D("Discrete Nodes", my_graph.vertex_positions);
        ps_cloud->setPointRadius(0.02);
        
        int K = rosy_degree;
        std::vector<Eigen::Vector3d> discrete_colors(num_v);
        for (int i = 0; i < num_v; ++i) {
            double angle = std::atan2(vertex_base_field[i].imag(), vertex_base_field[i].real());
            if (angle < 0) angle += 2 * M_PI;
            int bin = std::floor((angle / (2 * M_PI)) * K);
            if (bin == K) bin = K - 1; // Safety
            
            double hue = (double)bin / K;
            // Shift phase into [-pi, pi] for PhaseToRGB
            Eigen::Vector2d phase(std::cos(hue * 2 * M_PI - M_PI), std::sin(hue * 2 * M_PI - M_PI));
            discrete_colors[i] = core::ColorUtils::PhaseToRGB(phase);
        }
        ps_cloud->addColorQuantity("Discrete Phase", discrete_colors)->setEnabled(true);
    } else {
        polyscope::removePointCloud("Discrete Nodes", false);
    }
}

void update_visibility() {
    auto* ps_net = polyscope::getCurveNetwork("My Graph");
    if (!ps_net) return;

    if (auto* q = ps_net->getQuantity("Representative Vector")) q->setEnabled(show_rep_vector);
    if (auto* q = ps_net->getQuantity("Power Vector (z^N)")) q->setEnabled(show_power_vector);
    
    for (int k = 0; k < 8; ++k) {
        auto* q = ps_net->getQuantity("RoSy Branch " + std::to_string(k));
        if (q) q->setEnabled(show_rosy_field);
    }
}

// ----------------------------------------------------------------------
// Application Entry Point
// ----------------------------------------------------------------------

void myCallback() {
    ImGui::Text("N-RoSy Field Visualization");
    
    ImGui::Separator();
    
    bool needs_redraw = false;
    if (ImGui::SliderInt("Degree (N)", &rosy_degree, 1, 8)) needs_redraw = true;
    
    if (ImGui::SliderFloat("Edge Thickness", &edge_thickness, 0.001f, 0.05f)) {
        if (auto* ps_net = polyscope::getCurveNetwork("My Graph")) {
            ps_net->setRadius(edge_thickness);
        }
    }
    
    if (ImGui::Button("Reset Random Field")) {
        reset_field_random();
        needs_redraw = true;
    }
    ImGui::SameLine();
    if (ImGui::Button("Load Deterministic Field")) {
        reset_field_deterministic();
        needs_redraw = true;
    }
    
    ImGui::Separator();
    ImGui::Text("Visualization Options");
    
    bool vis_changed = false;
    if (ImGui::Checkbox("Show Representative Vector (z)", &show_rep_vector)) vis_changed = true;
    if (ImGui::Checkbox("Show Power Vector (z^N)", &show_power_vector)) vis_changed = true;
    if (ImGui::Checkbox("Show RoSy Field (N directions)", &show_rosy_field)) vis_changed = true;
    
    if (ImGui::Checkbox("Show Discrete Node Overlay", &show_discrete_point_cloud)) needs_redraw = true;

    if (vis_changed) update_visibility();

    ImGui::Separator();
    ImGui::Text("Edge Shading Metric");
    if (ImGui::RadioButton("Rep Vector Phase (Interpolated)", &edge_shading_mode, 0)) needs_redraw = true;
    if (ImGui::RadioButton("Power Vector Diff L2 Norm", &edge_shading_mode, 1)) needs_redraw = true;
    if (ImGui::RadioButton("Custom Evaluator", &edge_shading_mode, 2)) needs_redraw = true;

    if (edge_shading_mode == 2) {
        ImGui::Text("Evaluate custom metric (v1 = [a,b], v2 = [c,d])");
        if (ImGui::InputText("Expression", custom_distance_expr, sizeof(custom_distance_expr), ImGuiInputTextFlags_EnterReturnsTrue)) {
            needs_redraw = true;
        }
        if (last_te_err != 0) {
            ImGui::TextColored(ImVec4(1.0f, 0.0f, 0.0f, 1.0f), "Parse error at char %d! (Falling back to C++)", last_te_err);
        } else {
            ImGui::TextColored(ImVec4(0.0f, 1.0f, 0.0f, 1.0f), "Parsed successfully.");
        }
    }
    
    if (needs_redraw) {
        draw_graph();
    }
}

int main() {
    polyscope::init();

    my_graph = core::Graph::createGrid(8, 8, 1.0); // Slightly larger grid
    vertex_base_field.resize(my_graph.num_vertices);

    reset_field_deterministic();
    draw_graph();

    polyscope::state::userCallback = myCallback;
    polyscope::show();

    return 0;
}
