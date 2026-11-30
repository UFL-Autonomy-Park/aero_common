// SPDX-License-Identifier: MPL-2.0
#include <cmath>

#include <gtest/gtest.h>

#include "park_frame.hpp"

using aero_px4_interface::ParkFrame;
using aero_px4_interface::px4_reproject;

//The vehicle's park frame (aero_bringup/config/park_frame.yaml)
static const ParkFrame PARK(29.628147, -82.360333, 33.83072, 0.0);

//PX4's MapProjection::project (PX4 src/lib/geo/geo.cpp, v1.16.2), which
//px4_reproject inverts
static void px4_project(double ref_lat_deg, double ref_lon_deg, double lat_deg, double lon_deg, double &north_m, double &east_m) {
    const double rl = ref_lat_deg * M_PI / 180.0, rL = ref_lon_deg * M_PI / 180.0;
    const double l = lat_deg * M_PI / 180.0, L = lon_deg * M_PI / 180.0;
    const double cos_d_lon = cos(L - rL);
    const double c = acos(std::max(-1.0, std::min(1.0, sin(rl) * sin(l) + cos(rl) * cos(l) * cos_d_lon)));
    const double k = c > 0.0 ? c / sin(c) : 1.0;
    north_m = k * (cos(rl) * sin(l) - sin(rl) * cos(l) * cos_d_lon) * 6371000.0;
    east_m = k * cos(l) * sin(L - rL) * 6371000.0;
}

TEST(Px4Reproject, InvertsPx4Project) {
    double lat, lon, north, east;
    px4_reproject(29.6282776, -82.3605561, 35.4, -36.5, lat, lon);
    px4_project(29.6282776, -82.3605561, lat, lon, north, east);
    EXPECT_NEAR(north, 35.4, 1e-6);
    EXPECT_NEAR(east, -36.5, 1e-6);
}

TEST(Px4Reproject, OriginIsTheReference) {
    double lat, lon;
    px4_reproject(29.6282776, -82.3605561, 0.0, 0.0, lat, lon);
    EXPECT_DOUBLE_EQ(lat, 29.6282776);
    EXPECT_DOUBLE_EQ(lon, -82.3605561);
}

//Reference points: a park x, y, its latitude and longitude through the old
//UTM definition of the park frame (origin easting 368306.282, northing
//3278355.156, zone 17R, origin_r 0.6021965548550632 rad; pyproj), and
//PX4's local position of that point from an EKF origin elsewhere in the
//park, rounded to 1e-7 degrees as GPS_GLOBAL_ORIGIN sends it. The new frame
//matches the old one within the UTM scale error (6.5 mm across the net)
struct ReferencePoint {
    double ekf_lat_deg, ekf_lon_deg, east_m, north_m, x_m, y_m;
};

TEST(ParkFrame, Px4LocalToParkMatchesTheOldUtmFrame) {
    const ReferencePoint points[] = {
        {29.6282776, -82.3605561, -9.135413, -1.088947, -33.0, -6.0},
        {29.6282776, -82.3605561, 50.604665, -26.837552, 31.0, 6.0},
        {29.6281444, -82.3602729, -5.809244, 0.289302, 0.0, 0.0},
        {29.6279588, -82.3601044, -36.457394, 35.432876, -20.0, 4.0},
    };
    for (const auto &p : points) {
        double x, y, z;
        PARK.px4_local_to_park(p.ekf_lat_deg, p.ekf_lon_deg, 0.0, p.east_m, p.north_m, 0.0, x, y, z);
        EXPECT_NEAR(x, p.x_m, 0.01);
        EXPECT_NEAR(y, p.y_m, 0.01);
    }
}

TEST(ParkFrame, ZIsHeightAboveTheOriginGround) {
    const ParkFrame park(29.628147, -82.360333, 33.83072, -2.25);
    double x, y, z;
    park.px4_local_to_park(29.6282776, -82.3605561, -1.75, 0.0, 0.0, 3.5, x, y, z);
    EXPECT_NEAR(z, -1.75 + 3.5 + 2.25, 1e-12);
}

TEST(ParkFrame, EastIsRotationDegreesFromParkX) {
    double x, y;
    PARK.enu_to_park(1.0, 0.0, x, y);
    EXPECT_NEAR(atan2(y, x) * 180.0 / M_PI, 33.83072, 1e-9);
}

TEST(ParkFrame, RotationRoundTrips) {
    double east, north, x, y;
    PARK.park_to_enu(3.0, -4.0, east, north);
    PARK.enu_to_park(east, north, x, y);
    EXPECT_NEAR(x, 3.0, 1e-12);
    EXPECT_NEAR(y, -4.0, 1e-12);
}

TEST(ParkFrame, ParkToLatLonMatchesTheOldUtmFrame) {
    double lat, lon;
    PARK.park_to_lat_lon(31.0, 6.0, lat, lon);
    //0.01 m is about 9e-8 degrees here
    EXPECT_NEAR(lat, 29.6280362431, 1e-7);
    EXPECT_NEAR(lon, -82.3600325486, 1e-7);
}
