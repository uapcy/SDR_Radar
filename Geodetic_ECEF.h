#ifndef GEODETIC_ECEF_H
#define GEODETIC_ECEF_H

#include "globals.h"

// --- Coordinate Conversion Utilities ---

double deg2rad(double deg);
double rad2deg(double rad);

// Renamed to match usage in the project
void lla_to_ecef(double lat, double lon, double height, double *x, double *y, double *z);
void ecef_to_lla(double x, double y, double z, double *lat, double *lon, double *height);

// Added missing ENU to ECEF conversion function declaration
void enu_to_ecef(double e, double n, double u, double ref_lat, double ref_lon, 
                 double ref_x, double ref_y, double ref_z,
                 double *x, double *y, double *z);

// FIX: Added ECEF to ENU conversion declaration for UKF association
void ecef_to_enu(double x, double y, double z, double ref_lat, double ref_lon, 
                 double ref_x, double ref_y, double ref_z,
                 double *e, double *n, double *u);

// --- Geometric Utilities ---

double bearing_deg(double lat1, double lon1, double lat2, double lon2);
void offset_coordinates(double lat_deg, double lon_deg, double bearing_deg, 
                       double distance_m, double *out_lat, double *out_lon);

#endif // GEODETIC_ECEF_H