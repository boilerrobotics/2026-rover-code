#include <vector>
#include <numbers>
#include <iostream>

using namespace std;

struct Point {
    double x;
    double y;

    double distTo(Point other) {
        return hypot(other.x - x, other.y - y);
    }
};

vector<Point> path = {
    {0, 0},
    {3, 2},
    {3, 5},
    {9, 11}
};

Point position = { 0, 0 };
double orientation = 0;

// Desired lookahead distance
double ld = 0.8;
// Desired linear velocity
double v = 1.0;

int found_index = 0;

int sgn(double num) {
    return (num >= 0) ? 1 : -1;
}

double pure_pursuit_step() {

    auto [x0, y0] = position;

    // Update last found waypoint
    for (int i = found_index + 1; i < path.size(); i++) {
        if (position.distTo(path[i]) < ld) {
            found_index = i;
        } else {
            break;
        }
    }

    // Return to the last found waypoint if no goal points are found
    Point g = path[found_index];

    // If found_index is i - 1, we have reached the end
    // and must keep end as the goal point
    for (int i = found_index; i < path.size() - 1; i++) {

        // Find line-circle intersection
        // Subtract current coordinates to center at the origin
        double x1 = path[i].x - x0;
        double y1 = path[i].y - y0;
        double x2 = path[i + 1].x - x0;
        double y2 = path[i + 1].y - y0;

        double dx = x2 - x1;
        double dy = y2 - y1;

        double dr = hypot(dx, dy);
        double D = x1 * y2 - x2 * y1;

        double discriminant = pow(ld, 2) * pow(dr, 2) - pow(D, 2);
        int sgn_m = sgn(dx) * sgn(dy);

        if (discriminant >= 0) {
            Point p1 = {
                x0 + (D * dy - abs(dx) * sqrt(discriminant)) / pow(dr, 2),
                y0 + (-D * dx - sgn_m * abs(dy) * sqrt(discriminant)) / pow(dr, 2)
            };
            Point p2 = {
                x0 + (D * dy + abs(dx) * sqrt(discriminant)) / pow(dr, 2),
                y0 + (-D * dx + sgn_m * abs(dy) * sqrt(discriminant)) / pow(dr, 2)
            };

            // Check whether candidates are on the segment
            double min_x = min(path[i].x, path[i + 1].x);
            double min_y = min(path[i].y, path[i + 1].y);
            double max_x = max(path[i].x, path[i + 1].x);
            double max_y = max(path[i].y, path[i + 1].y);

            bool p1_valid = min_x <= p1.x && p1.x <= max_x &&
                min_y <= p1.y && p1.y <= max_y;
            bool p2_valid = min_x <= p2.x && p2.x <= max_x &&
                min_y <= p2.y && p2.y <= max_y;

            // Choose goal point
            if (p1_valid && p2_valid) {
                if (p1.distTo(path[i + 1]) < p2.distTo(path[i + 1])) {
                    g = p1;
                }
                else {
                    g = p2;
                }
            }
            else if (p1_valid) {
                g = p1;
            }
            else if (p2_valid) {
                g = p2;
            }
            else {
                break;
            }
        }
        else {
            break;
        }
    }

    // Calculate angular velocity to reach goal point
    double delta = atan2(g.y - y0, g.x - x0) - orientation;
    // Use position.distTo(g) for when moving to the last found waypoint or the end
    double omega_z = 2 * v * sin(delta) / position.distTo(g);

    return omega_z;
}

int main() {
    double dt = 0.1;
    while (position.distTo(path.back()) > dt * v) {
        double omega_z = pure_pursuit_step();
        orientation += omega_z * dt;
        position.x += cos(orientation) * v * dt;
        position.y += sin(orientation) * v * dt;
        cout << position.x << ", " << position.y << endl;
    }
}