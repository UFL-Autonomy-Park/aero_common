// SPDX-License-Identifier: MPL-2.0
#include "park_frame.hpp"

#include <cmath>

namespace aero_px4_interface {

//PX4's CONSTANTS_RADIUS_OF_EARTH (src/lib/geo/geo.h), used by its local projection
static constexpr double PX4_EARTH_RADIUS_M = 6371000.0;

void px4_reproject(double ref_lat_deg, double ref_lon_deg, double north_m, double east_m, double &lat_deg, double &lon_deg) {
    const double ref_lat_rad = ref_lat_deg * M_PI / 180.0;
    const double ref_lon_rad = ref_lon_deg * M_PI / 180.0;
    const double x_rad = north_m / PX4_EARTH_RADIUS_M;
    const double y_rad = east_m / PX4_EARTH_RADIUS_M;
    const double c = sqrt(x_rad * x_rad + y_rad * y_rad);
    //At the origin itself the formula below divides by zero
    if (c == 0.0) {
        lat_deg = ref_lat_deg;
        lon_deg = ref_lon_deg;
        return;
    }
    const double sin_c = sin(c);
    const double cos_c = cos(c);
    const double lat_rad = asin(cos_c * sin(ref_lat_rad) + (x_rad * sin_c * cos(ref_lat_rad)) / c);
    const double lon_rad = ref_lon_rad + atan2(y_rad * sin_c, c * cos(ref_lat_rad) * cos_c - x_rad * sin(ref_lat_rad) * sin_c);
    lat_deg = lat_rad * 180.0 / M_PI;
    lon_deg = lon_rad * 180.0 / M_PI;
}

ParkFrame::ParkFrame(double origin_lat_deg, double origin_lon_deg, double rotation_deg, double ground_height_m)
    : origin_(origin_lat_deg, origin_lon_deg, 0.0), rotation_rad_(rotation_deg * M_PI / 180.0), ground_height_m_(ground_height_m) {}

void ParkFrame::enu_to_park(double east, double north, double &x, double &y) const {
    x = cos(rotation_rad_)*east - sin(rotation_rad_)*north;
    y = sin(rotation_rad_)*east + cos(rotation_rad_)*north;
}

void ParkFrame::park_to_enu(double x, double y, double &east, double &north) const {
    east = cos(rotation_rad_)*x + sin(rotation_rad_)*y;
    north = -sin(rotation_rad_)*x + cos(rotation_rad_)*y;
}

void ParkFrame::px4_local_to_park(double ekf_lat_deg, double ekf_lon_deg, double ekf_alt_m,
                                  double east_m, double north_m, double up_m,
                                  double &x_m, double &y_m, double &z_m) const {
    double lat_deg, lon_deg, park_east_m, park_north_m, park_up_m;
    px4_reproject(ekf_lat_deg, ekf_lon_deg, north_m, east_m, lat_deg, lon_deg);
    origin_.Forward(lat_deg, lon_deg, 0.0, park_east_m, park_north_m, park_up_m);
    enu_to_park(park_east_m, park_north_m, x_m, y_m);
    z_m = ekf_alt_m + up_m - ground_height_m_;
}

void ParkFrame::park_to_lat_lon(double x_m, double y_m, double &lat_deg, double &lon_deg) const {
    double east_m, north_m, height_m;
    park_to_enu(x_m, y_m, east_m, north_m);
    origin_.Reverse(east_m, north_m, 0.0, lat_deg, lon_deg, height_m);
}

}  // namespace aero_px4_interface
