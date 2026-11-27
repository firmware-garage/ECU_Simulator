// profiles.cpp - the slot table. LCD and web list profiles in this order.
#include "obdsim.h"

namespace obdsim {

extern const Profile kVersa;
extern const Profile kImpala;
extern const Profile kSierra;
extern const Profile kSlot4;

static const Profile* const kSlots[kMaxProfiles] = {&kVersa, &kImpala, &kSierra, &kSlot4};

const Profile* profileAt(uint8_t slot) { return slot < kMaxProfiles ? kSlots[slot] : nullptr; }
uint8_t profileCount() { return kMaxProfiles; }

}  // namespace obdsim
