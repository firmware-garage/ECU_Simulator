//  profile_raptor.cpp - 2017 Ford F150 Raptor, 3.5l HO Ecoboost V6
//  (first injection, flex-fuel cpable,). 10R80 automatic.
//
//  Source: No capture available
//
//  VIN: 1FTFW1RGXHFA49679 scraped from CarFax.  1FT (United States, Ford 
//  Motor Compant, Truck) W1RG (F150 Raptor, 4-door, 4WD, HO 3.5l Turbo) H (MY2017)
//  F (Dearborn Truck Plant) A49679 (Authentic VIN)

#include "obdsim.h"

namespace obdsim {
namespace raptor {
static const uint8_t kPids[] = {0x01, 0x05, 0x0C, 0x0D, 0x11, 0x23};
static const ModuleDef kMods[] = {{"PCM", "PowertrainCtl", 0x7E0, 0x7E8, kPids, sizeof(kPids), nullptr, 0, 0x07, 0xE5, 0x00, 0x00, 0x00, true, "FORD-35HO-2017", 0, 0, 0.0f, 14.4f, 12.6f, 0, 0x0B, nullptr, 0}};
} // namespace raptor
} // namespace obdsim
