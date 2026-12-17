#ifndef UTILS_H
#define UTILS_H

#include <stdarg.h>
#include <stdio.h>
#include "globals.h" 

// Declares a simple logging function for printing formatted error messages.
void log_error(const char *format, ...);

// NOTE: The declaration for find_velocity_for_range_bin has been removed from this file.

#endif // UTILS_H