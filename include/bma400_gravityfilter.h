/*
 *   Copyright (C) 2017 Event-driven Perception for Robotics
 *   Author: arren.glover@iit.it
 *
 *   This program is free software: you can redistribute it and/or modify
 *   it under the terms of the GNU General Public License as published by
 *   the Free Software Foundation, either version 3 of the License, or
 *   (at your option) any later version.
 *
 *   This program is distributed in the hope that it will be useful,
 *   but WITHOUT ANY WARRANTY; without even the implied warranty of
 *   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *   GNU General Public License for more details.
 *
 *   You should have received a copy of the GNU General Public License
 *   along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#ifndef BMA400_GRAVITYFILTER_H
#define BMA400_GRAVITYFILTER_H

#include <algorithm>
#include <cmath>
#include <cstdint>

// Accelerometer-only specialization of the supplied Madgwick IMU update.
class Bma400GravityFilter {
public:
    struct Estimate {
        double gravityX;
        double gravityY;
        double gravityZ;
        double verticalSpecificForce;
        double verticalLinearAcceleration;
    };

    bool update(std::uint32_t featherUs, double ax, double ay, double az, Estimate& result) {
        const double magnitude = std::hypot(std::hypot(ax, ay), az);
        if (!std::isfinite(magnitude)) return false;

        // Unsigned subtraction also handles normal rollover of the Feather clock.
        const std::uint32_t elapsedUs = featherUs - previousUs_;
        previousUs_ = featherUs;
        if (magnitude > 1e-6) {
            const double x = ax / magnitude;
            const double y = ay / magnitude;
            const double z = az / magnitude;
            if (!initialized_) {
                initialize(x, y, z);
            } else if (elapsedUs > 0 && elapsedUs <= 250000) {
                correct(x, y, z, elapsedUs * 1e-6);
            }
        }
        if (!initialized_) return false;

        // The stationary accelerometer direction defines world +Z (up).
        constexpr double standardGravity = 9.80665;
        const double upX = 2.0 * (x_ * z_ - w_ * y_);
        const double upY = 2.0 * (w_ * x_ + y_ * z_);
        const double upZ = 1.0 - 2.0 * (x_ * x_ + y_ * y_);
        const double vertical = ax * upX + ay * upY + az * upZ;
        result = {standardGravity * upX, standardGravity * upY, standardGravity * upZ,
                  vertical, vertical - standardGravity};
        return std::isfinite(vertical);
    }

private:
    void initialize(double x, double y, double z) {
        const double horizontal = std::hypot(x, y);
        const double halfTilt = 0.5 * std::atan2(horizontal, z);
        w_ = std::cos(halfTilt);
        const double sinHalfTilt = std::sin(halfTilt);
        // If exactly upside down, choose a rotation about sensor X.
        x_ = horizontal > 0.0 ? sinHalfTilt * (y / horizontal) : sinHalfTilt;
        y_ = horizontal > 0.0 ? -sinHalfTilt * (x / horizontal) : 0.0;
        z_ = 0.0;
        initialized_ = true;
    }

    void correct(double x, double y, double z, double dt) {
        const double upX = 2.0 * (x_ * z_ - w_ * y_);
        const double upY = 2.0 * (w_ * x_ + y_ * z_);
        const double upZ = 1.0 - 2.0 * (x_ * x_ + y_ * y_);
        const double errorX = upX - x;
        const double errorY = upY - y;
        const double errorZ = upZ - z;

        // Jacobian-transpose correction from the Madgwick gravity objective.
        const double gradW = 2.0 * (-y_ * errorX + x_ * errorY);
        const double gradX = 2.0 * (z_ * errorX + w_ * errorY - 2.0 * x_ * errorZ);
        const double gradY = 2.0 * (-w_ * errorX + z_ * errorY - 2.0 * y_ * errorZ);
        const double gradZ = 2.0 * (x_ * errorX + y_ * errorY);
        const double gradNorm = std::hypot(std::hypot(gradW, gradX), std::hypot(gradY, gradZ));
        if (gradNorm <= 1e-12) {
            if (upX * x + upY * y + upZ * z < 0.0) initialize(x, y, z);
            return;
        }

        // The original filter's minimum beta applies in the absence of gyro
        // data. Cap the scale near convergence to avoid a fixed-step oscillation.
        constexpr double beta = 0.2;
        const double scale = std::min(beta * dt / gradNorm, 0.125);
        w_ -= scale * gradW;
        x_ -= scale * gradX;
        y_ -= scale * gradY;
        z_ -= scale * gradZ;
        const double norm = std::hypot(std::hypot(w_, x_), std::hypot(y_, z_));
        w_ /= norm;
        x_ /= norm;
        y_ /= norm;
        z_ /= norm;
    }

    std::uint32_t previousUs_ = 0;
    bool initialized_ = false;
    double w_ = 1.0;
    double x_ = 0.0;
    double y_ = 0.0;
    double z_ = 0.0;
};

#endif