// Bullet's own profile (btQuickprof, on in 2.87 unless BT_NO_PROFILE): what
// each of its zones took since the last reset, as text, for the benchmarks
// of sw-core's `prof`. Reading it changes nothing of the simulation.
//
// It is off unless asked for (swb_profile_enable): every zone, down to each
// pair of children of two compounds (btCompoundCompoundLeafCallback::
// Process), reads the clock twice and walks the profile's tree, which costs
// the step more than some of the work it times. Off, Bullet's zones call
// two empty functions (btSetCustomEnterProfileZoneFunc, Bullet's own hook);
// nothing Bullet computes depends on them.
#include "LinearMath/btQuickprof.h"

#include <cstdio>
#include <cstring>
#include <string>

namespace {

#ifndef BT_NO_PROFILE
void walk(CProfileIterator* it, int depth, std::string& out) {
    int count = 0;
    for (it->First(); !it->Is_Done(); it->Next()) count++;
    for (int c = 0; c < count; c++) {
        it->First();
        for (int k = 0; k < c; k++) it->Next();
        char line[512];
        snprintf(line, sizeof line, "%*s%s %.3f ms %d calls\n", depth * 2, "", it->Get_Current_Name(), (double)it->Get_Current_Total_Time(),
                 it->Get_Current_Total_Calls());
        out += line;
        it->Enter_Child(c);
        walk(it, depth + 1, out);
        it->Enter_Parent();
    }
}
#endif

bool profile_on = false;
btEnterProfileZoneFunc* default_enter = 0;
btLeaveProfileZoneFunc* default_leave = 0;

void enter_none(const char*) {}
void leave_none() {}

}  // namespace

// Whether Bullet's zones are timed now (parallel.cpp: not made for threads).
bool swb_profile_is_on() { return profile_on; }

extern "C" {

// Bullet's zones timed from now on, or not (the default).
void swb_profile_enable(int on) {
    if (!default_enter) {
        default_enter = btGetCurrentEnterProfileZoneFunc();
        default_leave = btGetCurrentLeaveProfileZoneFunc();
    }
    profile_on = on != 0;
    btSetCustomEnterProfileZoneFunc(profile_on ? default_enter : enter_none);
    btSetCustomLeaveProfileZoneFunc(profile_on ? default_leave : leave_none);
}

// What swb_profile_enable last said, put in place (by each new world, so
// that the profile is off until it is asked for).
void swb_profile_apply(void) { swb_profile_enable(profile_on ? 1 : 0); }

// Writes up to `capacity` bytes of the profile of this thread; returns its
// whole length.
size_t swb_profile_text(char* out, size_t capacity) {
#ifndef BT_NO_PROFILE
    CProfileIterator* it = CProfileManager::Get_Iterator();
    std::string text;
    if (it) {
        walk(it, 0, text);
        CProfileManager::Release_Iterator(it);
    }
    memcpy(out, text.data(), text.size() < capacity ? text.size() : capacity);
    return text.size();
#else
    (void)out;
    (void)capacity;
    return 0;
#endif
}

void swb_profile_reset(void) {
#ifndef BT_NO_PROFILE
    CProfileManager::Reset();
#endif
}

}  // extern "C"
