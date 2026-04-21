#ifndef PPCA_SRC_HPP
#define PPCA_SRC_HPP

#include "math.h"

class Controller {

public:
    Controller(const Vec &_pos_tar, double _v_max, double _r, int _id, Monitor *_monitor) {
        pos_tar = _pos_tar;
        v_max = _v_max;
        r = _r;
        id = _id;
        monitor = _monitor;
    }

    void set_pos_cur(const Vec &_pos_cur) {
        pos_cur = _pos_cur;
    }

    void set_v_cur(const Vec &_v_cur) {
        v_cur = _v_cur;
    }

private:
    int id;
    Vec pos_tar;
    Vec pos_cur;
    Vec v_cur;
    double v_max, r;
    Monitor *monitor;

    // Utility: clamp magnitude
    Vec clamp_speed(const Vec &v, double vmax) const {
        double n = v.norm();
        if (n <= vmax) return v;
        return v * (vmax / n);
    }

    // Simple time-to-collision check with another robot
    bool will_collide_with(const Vec &my_v, int other_id) const {
        if (other_id == id) return false;
        Vec p_i = pos_cur;
        Vec p_j = monitor->get_pos_cur(other_id);
        Vec v_j = monitor->get_v_cur(other_id);
        double r_i = r;
        double r_j = monitor->get_r(other_id);

        Vec dp = p_i - p_j;
        Vec dv = my_v - v_j;

        // If moving apart (project >= 0), ignore
        double project = dp.dot(dv);
        if (project >= 0) return false;

        double dvn = dv.norm();
        if (dvn < 1e-12) {
            // Relative velocity nearly zero; check current distance and at dt end
            double dist2_now = dp.norm_sqr();
            double delta_r = r_i + r_j - EPSILON; // slightly shrink to be conservative
            if (dist2_now <= delta_r * delta_r) return true;
            double dist2_end = (dp + dv * TIME_INTERVAL).norm_sqr();
            return dist2_end <= delta_r * delta_r;
        }

        double t_proj = -project / dvn; // distance along dv direction until closest
        double delta_r = r_i + r_j - EPSILON; // be conservative
        double min_dis2;
        if (t_proj < dvn * TIME_INTERVAL) {
            min_dis2 = dp.norm_sqr() - (project * project) / (dvn * dvn);
        } else {
            Vec dp_end = dp + dv * TIME_INTERVAL;
            min_dis2 = dp_end.norm_sqr();
        }
        return min_dis2 <= delta_r * delta_r;
    }

    bool safe_against_all(const Vec &my_v) const {
        int n = monitor->get_robot_number();
        for (int j = 0; j < n; ++j) {
            if (j == id) continue;
            if (will_collide_with(my_v, j)) return false;
        }
        return true;
    }

public:

    Vec get_v_next() {
        // Desired velocity towards target
        Vec to_tar = pos_tar - pos_cur;
        // Stop if very close
        if (to_tar.norm() <= 1e-6) {
            return Vec();
        }

        Vec desired = clamp_speed(to_tar.normalize() * v_max, v_max);

        // If current warning suggests problem, slow down a bit
        if (monitor->get_warning()) {
            desired = desired * 0.7;
        }

        // Try straight desired first
        if (safe_against_all(desired)) return desired;

        // Sample alternative velocities by rotating and scaling
        const double scales[] = {1.0, 0.8, 0.6, 0.4, 0.2};
        const int angle_steps = 12; // 30 degrees step
        for (double sc : scales) {
            for (int k = 1; k <= angle_steps; ++k) {
                double ang = (2 * PI / angle_steps) * k;
                Vec v1 = desired.rotate(ang) * sc;
                if (safe_against_all(v1)) return clamp_speed(v1, v_max);
                Vec v2 = desired.rotate(-ang) * sc;
                if (safe_against_all(v2)) return clamp_speed(v2, v_max);
            }
        }

        // As last resort: stop
        return Vec();
    }
};

#endif //PPCA_SRC_HPP
