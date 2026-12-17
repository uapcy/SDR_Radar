#ifndef UKF_tracking_H
#define UKF_tracking_H

#include "globals.h"

#define UKF_2_HEADER_DBG_ENABLED 1

void ukf_install_safe_gsl_handler(void);
void ukf_init(UKF *ukf, double initial_state[6], double initial_covariance[6][6]);
void ukf_generate_sigma_points(UKF *ukf, double sigma_points[6][UKF_SIGMA_POINTS]);
void ukf_predict(UKF *ukf, double dt);
void ukf_update(UKF *ukf, double z[3]);

#define UKF_1D_SIGMA_POINTS 5

typedef struct UKF_1D_t {
    double x[2];
    double P[2][2];
    double Q[2][2];
    double R[1][1];
    double weights_mean[UKF_1D_SIGMA_POINTS];
    double weights_cov[UKF_1D_SIGMA_POINTS];
    int id;
    bool active;
    DWORD last_update;
    unsigned int track_uid;
} UKF_1D;

void ukf_1d_init(UKF_1D *ukf, double initial_state[2], double initial_covariance[2][2]);
void ukf_1d_predict(UKF_1D *ukf, double dt);
void ukf_1d_update(UKF_1D *ukf, double measurement_range);

void initialize_ukf_trackers(UKF* trackers, int num_trackers);
void predict_and_prune_ukf_tracks(UKF* trackers, int num_trackers, double dt, DWORD current_time);

void associate_and_update_ukf_tracks(UKF* trackers, int num_trackers,
                                     TrackedTarget* detections, int detection_count,
                                     double az_deg, double el_deg, DWORD current_time);
void convert_ukf_to_tracked_target(const UKF* ukf, TrackedTarget* target);

void associate_and_update_1d_tracks(UKF_1D* trackers, index_t* detected_indices, int detection_count,
                                    const float rd_matrix[LAGS][DOPPLERS], DWORD current_time);

#endif