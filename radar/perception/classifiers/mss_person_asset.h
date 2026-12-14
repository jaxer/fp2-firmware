#ifndef FP2_RADAR_MSS_PERSON_ASSET_H
#define FP2_RADAR_MSS_PERSON_ASSET_H

#include "person_detection.h"

// The factory normal-mode package stays in flash outside the release banks.
// Read-only startup adapter: no QSPI ownership or flash writes in this module.
typedef bool (*Fp2MssPersonAssetRead)(void *context, uint32_t address, void *output, size_t size);

// Load the person-classifier table from that package.
// Reject an unsupported/corrupt initializer and clear model on failure. No
// vendor coefficient bytes are embedded in this source or the product image.
bool fp2_mss_person_asset_load(Fp2RadarPersonModel *model,
                                Fp2MssPersonAssetRead read, void *context);

#endif
