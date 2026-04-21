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

    // Proper rotation (counter-clockwise)
    Vec rot(const Vec &v, double theta) const {
        double c = std::cos(theta);
        double s = std::sin(theta);
        return Vec(v.x * c - v.y * s, v.x * s + v.y * c);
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
        double delta_r = r_i + r_j;
        double min_dis2;
        if (t_proj < dvn * TIME_INTERVAL) {
            min_dis2 = dp.norm_sqr() - (project * project) / (dvn * dvn);
        } else {
            Vec dp_end = dp + dv * TIME_INTERVAL;
            min_dis2 = dp_end.norm_sqr();
        }
        return min_dis2 <= delta_r * delta_r - EPSILON;
    }

    bool safe_against_all(const Vec &my_v) const {
        int n = monitor->get_robot_number();
        for (int j = 0; j < n; ++j) {
            if (j == id) continue;
            if (will_collide_with(my_v, j)) return false;
        }
        return true;
    }

    // Clearance penalty at end-of-step; lower is better
    double clearance_penalty(const Vec &my_v) const {
        double pen = 0.0;
        Vec pi1 = pos_cur + my_v * TIME_INTERVAL;
        int n = monitor->get_robot_number();
        for (int j = 0; j < n; ++j) {
            if (j == id) continue;
            Vec pj1 = monitor->get_pos_cur(j) + monitor->get_v_cur(j) * TIME_INTERVAL;
            double rs = r + monitor->get_r(j);
            double d = (pi1 - pj1).norm() - rs;
            if (d < 0) return 1e9; // unsafe if used without safe check
            pen += 1.0 / (d + 1e-3);
        }
        return pen;
    }

    // Time-to-collision penalty within the interval (approximate)
    double ttc_penalty(const Vec &my_v) const {
        double pen = 0.0;
        int n = monitor->get_robot_number();
        for (int j = 0; j < n; ++j) {
            if (j == id) continue;
            Vec dp = pos_cur - monitor->get_pos_cur(j);
            Vec dv = my_v - monitor->get_v_cur(j);
            double proj = dp.dot(dv);
            double dv2 = dv.norm_sqr();
            if (proj >= 0 || dv2 < 1e-12) continue;
            double t = -proj / dv2; // time to closest approach
            if (t >= 0 && t <= TIME_INTERVAL) {
                pen += 1.0 / (t + 1e-3);
            }
        }
        return pen;
    }

    public:

    Vec get_v_next() {
        // Desired velocity towards target
        Vec to_tar = pos_tar - pos_cur;
        double dist = to_tar.norm();
        // Stop if very close
        if (dist <= EPSILON) {
            return Vec();
        }

        // Aim speed to avoid overshoot and speeding margin
        double max_step_speed = dist / TIME_INTERVAL;
        double speed_cap = std::min(v_max * 0.95, max_step_speed);
        Vec desired = to_tar.normalize() * speed_cap;
        // Smooth with current velocity to reduce oscillation
        desired = clamp_speed(desired * 0.6 + v_cur * 0.4, v_max * 0.98);

        // Repulsion from nearby robots
        Vec repel;
        int n = monitor->get_robot_number();
        for (int j = 0; j < n; ++j) {
            if (j == id) continue;
            Vec dp = pos_cur - monitor->get_pos_cur(j);
            double d = dp.norm();
            double rs = r + monitor->get_r(j);
            double margin = rs + 0.5; // safety margin
            if (d < margin) {
                // Prefer slowing rather than full stop when yielding to lower-id
                if (j < id && d < rs + 0.2) {
                    desired = desired * 0.5;
                }
                double w = (margin - d) / margin; // 0..1
                repel += dp.normalize() * (w * v_max * 0.6);
            }
        }
        desired += repel;
        desired = clamp_speed(desired, v_max * 0.95);

        // If current warning suggests problem, slow down a bit more
        if (monitor->get_warning()) {
            desired = desired * 0.6;
        }

        // Apply id-based bias if previously collided (to break symmetry)
        auto last_cols = monitor->get_collision(id);
        if (!last_cols.empty()) {
            double bias = ((id % 2 == 0) ? 1 : -1) * (PI / 12.0);
            desired = rot(desired, bias) * 0.8;
        }

        // Try straight desired first
        if (safe_against_all(desired)) return desired;

        // Build candidate set: desired, current, stop, rotated, and tangents
        Vec best_v;
        double best_score = 1e300;
        bool found = false;
        auto consider = [&](const Vec &cand) {
            Vec v = clamp_speed(cand, v_max * 0.98);
            if (!safe_against_all(v)) return;
            Vec next_pos = pos_cur + v * TIME_INTERVAL;
            double dist_next = (pos_tar - next_pos).norm();
            double cpen = clearance_penalty(v);
            double tpen = ttc_penalty(v);
            double dev = (v - desired).norm();
            double score = dist_next + 1.5 * cpen + 0.3 * tpen + 0.02 * dev;
            if (score < best_score) {
                best_score = score;
                best_v = v;
                found = true;
            }
        };

        consider(desired);
        consider(v_cur);
        consider(Vec());

        const int angle_steps = 24; // 15 degrees
        for (int k = 1; k <= angle_steps; ++k) {
            double ang = (2 * PI / angle_steps) * k;
            consider(rot(desired, ang));
            consider(rot(desired, -ang));
        }

        // Tangent directions near neighbors
        int nrb = monitor->get_robot_number();
        for (int j = 0; j < nrb; ++j) {
            if (j == id) continue;
            Vec dp = pos_cur - monitor->get_pos_cur(j);
            double d = dp.norm();
            double rs = r + monitor->get_r(j);
            if (d < rs + 2.0) {
                Vec t1 = rot(dp.normalize(), PI / 2);
                Vec t2 = rot(dp.normalize(), -PI / 2);
                consider(t1 * (speed_cap * 0.7));
                consider(t2 * (speed_cap * 0.7));
            }
        }

        if (found) return best_v;

        // As last resort: stop
        return Vec();
    }
};

#endif //PPCA_SRC_HPP
