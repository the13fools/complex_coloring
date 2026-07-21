#pragma once

#include <Eigen/Core>
#include <cmath>
#include <vector>

namespace core {

class ColorUtils {
public:
    // Convert an angle and radius (from a complex phase) to RGB color
    static Eigen::Vector3d PhaseToRGB(const Eigen::Vector2d& phase) {
        double r = phase.norm();
        double angle = std::atan2(phase.y(), phase.x());
        
        // Map angle from [-pi, pi] to hue [0, 1]
        double hue = (angle + M_PI) / (2.0 * M_PI);
        
        // Saturation is 1 unless r < 1, then it fades to white
        // Value (brightness) is 1 unless r > 1, then it darkens
        double saturation = std::min(1.0, r);
        double value = std::min(1.0, 1.0 / std::max(1e-8, r));
        
        return hsv2rgb(hue, saturation, value);
    }

    // Convert an array of phases to an array of RGB colors
    static std::vector<Eigen::Vector3d> PhasesToColors(const std::vector<Eigen::Vector2d>& phases) {
        std::vector<Eigen::Vector3d> colors(phases.size());
        for (size_t i = 0; i < phases.size(); ++i) {
            colors[i] = PhaseToRGB(phases[i]);
        }
        return colors;
    }

private:
    static Eigen::Vector3d hsv2rgb(double h, double s, double v) {
        if (s == 0.0) { return Eigen::Vector3d(v, v, v); }
        
        h = std::fmod(h, 1.0);
        if (h < 0.0) h += 1.0;
        h *= 6.0;
        
        int i = std::floor(h);
        double f = h - i;
        double p = v * (1.0 - s);
        double q = v * (1.0 - s * f);
        double t = v * (1.0 - s * (1.0 - f));
        
        switch (i) {
            case 0: return Eigen::Vector3d(v, t, p);
            case 1: return Eigen::Vector3d(q, v, p);
            case 2: return Eigen::Vector3d(p, v, t);
            case 3: return Eigen::Vector3d(p, q, v);
            case 4: return Eigen::Vector3d(t, p, v);
            case 5: return Eigen::Vector3d(v, p, q);
            default: return Eigen::Vector3d(v, t, p); // Should never reach
        }
    }
};

} // namespace core
