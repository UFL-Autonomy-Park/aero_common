// SPDX-License-Identifier: MPL-2.0
#ifndef AERO_PX4_INTERFACE_PARK_FRAME_HPP
#define AERO_PX4_INTERFACE_PARK_FRAME_HPP

#include <GeographicLib/LocalCartesian.hpp>

namespace aero_px4_interface {

//PX4's local position (north, east, in meters from its EKF origin) back to
//latitude and longitude: the inverse of PX4's MapProjection::project, a
//spherical azimuthal equidistant projection (PX4 src/lib/geo/geo.cpp,
//MapProjection::reproject, v1.16.2)
void px4_reproject(double ref_lat_deg, double ref_lon_deg, double north_m, double east_m, double &lat_deg, double &lon_deg);

//The Autonomy Park frame (README, "The park frame"): x and y on the WGS-84
//ellipsoid's tangent plane at the park origin, +x rotation_deg clockwise
//from east; z the height above the ground at the origin. No ROS here, so it
//is unit tested on its own (test/test_park_frame.cpp)
class ParkFrame {
public:
    ParkFrame(double origin_lat_deg, double origin_lon_deg, double rotation_deg, double ground_height_m);

    //Rotate a horizontal vector between east/north and the park's x/y
    void enu_to_park(double east, double north, double &x, double &y) const;
    void park_to_enu(double x, double y, double &east, double &north) const;

    //PX4's local position (ENU, from MAVROS's local_position/pose) to the
    //park frame. ekf_alt_m is the EKF origin's WGS-84 ellipsoidal altitude
    //(mavros/global_position/gp_origin). The local position goes back to
    //latitude and longitude with PX4's own projection, then onto the park's
    //tangent plane; z adds back the origin altitude, which PX4 captures at
    //its first GNSS fix and so differs from boot to boot
    void px4_local_to_park(double ekf_lat_deg, double ekf_lon_deg, double ekf_alt_m,
                           double east_m, double north_m, double up_m,
                           double &x_m, double &y_m, double &z_m) const;

    //A park x, y to latitude and longitude
    void park_to_lat_lon(double x_m, double y_m, double &lat_deg, double &lon_deg) const;

    double rotation_rad() const { return rotation_rad_; }

private:
    GeographicLib::LocalCartesian origin_;
    double rotation_rad_;
    double ground_height_m_;
};

}  // namespace aero_px4_interface

#endif
