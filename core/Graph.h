#pragma once

#include <vector>
#include <array>
#include <Eigen/Core>

namespace core {

struct Graph {
    int num_vertices;
    std::vector<Eigen::Vector3d> vertex_positions;
    std::vector<std::array<int, 2>> edges;

    // Helper to generate a 2D grid graph
    static Graph createGrid(int rows, int cols, double spacing = 1.0) {
        Graph g;
        g.num_vertices = rows * cols;
        g.vertex_positions.resize(g.num_vertices);

        // Center the grid around the origin
        double offset_x = (cols - 1) * spacing / 2.0;
        double offset_y = (rows - 1) * spacing / 2.0;

        for (int i = 0; i < rows; ++i) {
            for (int j = 0; j < cols; ++j) {
                int idx = i * cols + j;
                g.vertex_positions[idx] = Eigen::Vector3d(j * spacing - offset_x, i * spacing - offset_y, 0.0);

                // Add edges (horizontal right and vertical down)
                if (j < cols - 1) {
                    g.edges.push_back({idx, idx + 1});
                }
                if (i < rows - 1) {
                    g.edges.push_back({idx, idx + cols});
                }
            }
        }
        return g;
    }

    // Helper to generate a ring graph
    static Graph createRing(int num_nodes, double radius = 1.0) {
        Graph g;
        g.num_vertices = num_nodes;
        g.vertex_positions.resize(num_nodes);
        
        for (int i = 0; i < num_nodes; ++i) {
            double theta = 2.0 * M_PI * i / num_nodes;
            g.vertex_positions[i] = Eigen::Vector3d(std::cos(theta) * radius, std::sin(theta) * radius, 0.0);
            g.edges.push_back({i, (i + 1) % num_nodes});
        }
        return g;
    }
};

} // namespace core
