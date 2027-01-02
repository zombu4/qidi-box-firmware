#ifndef __GENERIC_ARMCM_RESET_H
#define __GENERIC_ARMCM_RESET_H

// Request that the bootloader start in bootloader mode on the next reset
// (defined in armcm_reset.c).
void try_request_canboot(void);

#endif // armcm_reset.h
