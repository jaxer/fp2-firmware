#ifndef FP2_RADAR_MSS_RELEASE_PORT_H
#define FP2_RADAR_MSS_RELEASE_PORT_H

#include "release_install.h"
#include "radar_install_wire.h"

bool fp2_mss_install_request(Fp2RadarInstall *install, uint32_t running, bool recovery,
                             Fp2InstallMessage *message, const uint8_t *block);

#endif
