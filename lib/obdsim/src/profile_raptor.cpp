//  profile_raptor.cpp - 2017 Ford F150 Raptor, 3.5l HO Ecoboost V6
//  (first injection, flex-fuel cpable,). 10R80 automatic.
//
//  Source: No capture available
//
//  VIN: 1FTFW1RGXHFA49679 scraped from CarFax.  1FT (United States, Ford 
//  Motor Company, Truck) W1RG (F150 Raptor, 4-door, 4WD, HO 3.5l Turbo) H (MY2017)
//  F (Dearborn Truck Plant) A49679 (Authentic VIN)

#include "obdsim.h"

namespace obdsim {
namespace raptor {

//  UNMEASURED lists.  These PIDS are available on this platform.
static const uint8_t kEcmPids[] = {0x01, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0B, 0x0C, 0x0D, 0x0E,
                                   0x0F, 0x11, 0x13, 0x15, 0x19, 0x1C, 0x1F, 0x21, 0x23, 0x24, 0x28, 0x2E,
                                   0x2F, 0x30, 0x31, 0x32, 0x33, 0x3C, 0x3D, 0x3E, 0x3F, 0x42, 0x43, 0x44,
                                   0x45, 0x46, 0x47, 0x49, 0x4A, 0x4C, 0x68, 0x6F, 0x70};
static const uint8_t kTcmPids[] = {0x1674, 0x1E12, 0x1E14, 0x1E16, 0x1E19, 0x1E1C, 0x1E23, 0x1E24};


static const uint8_t kPids[] = {0x01, 0x05, 0x0C, 0x0D, 0x11, 0x23};
static const ModuleDef kMods[] = {{"PCM", "PowertrainCtl", 0x7E0, 0x7E8, kPids, sizeof(kPids), nullptr, 0, 0x07, 0xE5, 0x00, 0x00, 0x00, true, "FORD-35HO-2017", 0, 0, 0.0f, 14.4f, 12.6f, 0, 0x0B, nullptr, 0}};
} // namespace raptor
} // namespace obdsim
