#include "Geodetic_ECEF.h"
#include <math.h>
#include <stdio.h>
#include "globals.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

double deg2rad(double deg) { return deg * M_PI / 180.0; }
double rad2deg(double rad) { return rad * 180.0 / M_PI; }

void lla_to_ecef(double lat, double lon, double height, double *x, double *y, double *z) {
    if (!x || !y || !z) return;
    if (!isfinite(lat) || !isfinite(lon) || !isfinite(height)) {
        printf("[GEO-DBG] Non-finite LLA input in lla_to_ecef (lat=%.6f, lon=%.6f, h=%.2f)\n",
               lat, lon, height);
        fflush(stdout);
        *x = 0.0; *y = 0.0; *z = 0.0;
        return;
    }
    double a = 6378137.0;
    double e_sq = 6.69437999014e-3; // e^2
    lat = deg2rad(lat);
    lon = deg2rad(lon);
    double N = a / sqrt(1 - e_sq * sin(lat) * sin(lat));
    *x = (N + height) * cos(lat) * cos(lon);
    *y = (N + height) * cos(lat) * sin(lon);
    *z = ((1 - e_sq) * N + height) * sin(lat);
}

void ecef_to_lla(double x, double y, double z, double *lat, double *lon, double *height) {
    if (!lat || !lon || !height) return;
    if (!isfinite(x) || !isfinite(y) || !isfinite(z)) {
        printf("[GEO-DBG] Non-finite ECEF input in ecef_to_lla (%.2f, %.2f, %.2f)\n",
               x, y, z);
        fflush(stdout);
        *lat = 0.0; *lon = 0.0; *height = 0.0;
        return;
    }
    double a = 6378137.0;
    double e_sq = 6.69437999014e-3;
    double b = sqrt(a * a * (1 - e_sq));
    double ep_sq = (a * a - b * b) / (b * b);
    double p = sqrt(x * x + y * y);
    double th = atan2(a * z, b * p);

    *lon = atan2(y, x);
    *lat = atan2((z + ep_sq * b * pow(sin(th), 3)), (p - e_sq * a * pow(cos(th), 3)));
    double N = a / sqrt(1 - e_sq * sin(*lat) * sin(*lat));
    double denom = cos(*lat);
    *height = (fabs(denom) > 1e-12) ? (p / denom - N) : (fabs(z) - b);

    *lat = rad2deg(*lat);
    *lon = rad2deg(*lon);
}

void enu_to_ecef(double e, double n, double u, double ref_lat, double ref_lon, 
                 double ref_x, double ref_y, double ref_z,
                 double *x, double *y, double *z) {
    if (!x || !y || !z) return;
    double lat_rad = deg2rad(ref_lat);
    double lon_rad = deg2rad(ref_lon);

    double sin_lat = sin(lat_rad);
    double cos_lat = cos(lat_rad);
    double sin_lon = sin(lon_rad);
    double cos_lon = cos(lon_rad);

    double dx = -sin_lon * e - cos_lon * sin_lat * n + cos_lon * cos_lat * u;
    double dy = cos_lon * e - sin_lon * sin_lat * n + sin_lon * cos_lat * u;
    double dz = cos_lat * n + sin_lat * u;

    *x = ref_x + dx;
    *y = ref_y + dy;
    *z = ref_z + dz;
}

// FIX: Added missing ECEF to ENU conversion for UKF
void ecef_to_enu(double x, double y, double z, double ref_lat, double ref_lon, 
                 double ref_x, double ref_y, double ref_z,
                 double *e, double *n, double *u) {
    if (!e || !n || !u) return;
    double lat_rad = deg2rad(ref_lat);
    double lon_rad = deg2rad(ref_lon);

    double sin_lat = sin(lat_rad);
    double cos_lat = cos(lat_rad);
    double sin_lon = sin(lon_rad);
    double cos_lon = cos(lon_rad);

    double dx = x - ref_x;
    double dy = y - ref_y;
    double dz = z - ref_z;

    *e = -sin_lon * dx + cos_lon * dy;
    *n = -sin_lat * cos_lon * dx - sin_lat * sin_lon * dy + cos_lat * dz;
    *u = cos_lat * cos_lon * dx + cos_lat * sin_lon * dy + sin_lat * dz;
}

double bearing_deg(double lat1, double lon1, double lat2, double lon2) {
    lat1 = deg2rad(lat1);
    lon1 = deg2rad(lon1);
    lat2 = deg2rad(lat2);
    lon2 = deg2rad(lon2);
    double y = sin(lon2 - lon1) * cos(lat2);
    double x = cos(lat1) * sin(lat2) - sin(lat1) * cos(lat2) * cos(lon2 - lon1);
    return fmod(rad2deg(atan2(y, x)) + 360.0, 360.0);
}

void offset_coordinates(double lat_deg, double lon_deg, double bearing_deg, 
                       double distance_m, double *out_lat, double *out_lon) {
    if (!out_lat || !out_lon) return;
    double R = 6371000.0;
    double bearing_rad = deg2rad(bearing_deg);
    double lat_rad = deg2rad(lat_deg);
    double lon_rad = deg2rad(lon_deg);

    double sin_arg = sin(lat_rad) * cos(distance_m / R) +
                     cos(lat_rad) * sin(distance_m / R) * cos(bearing_rad);
    if (sin_arg > 1.0) sin_arg = 1.0;
    if (sin_arg < -1.0) sin_arg = -1.0;

    double new_lat = asin(sin_arg);
    double new_lon = lon_rad + atan2(sin(bearing_rad) * sin(distance_m / R) * cos(lat_rad),
                         cos(distance_m / R) - sin(lat_rad) * sin(new_lat));

    *out_lat = rad2deg(new_lat);
    *out_lon = rad2deg(new_lon);
}