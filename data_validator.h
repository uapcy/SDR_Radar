#ifndef DATA_VALIDATOR_H
#define DATA_VALIDATOR_H

// This function validates the current block of I/Q data in the global buffers
// and populates the signal_metrics struct with calculated values like SNR and power.
void validate_iq_block(void);

#endif // DATA_VALIDATOR_H