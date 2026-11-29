#pragma once
#include <cstdint>
namespace ffheater {
class SensorOtaLock {
public:
    enum State : uint8_t { IDLE=0, QUEUED=1, SENT=2, AP_READY=3, RECOVERY=4 };
    State state() const { return state_; }
    bool locked() const { return state_ != IDLE; }
    bool queued() const { return state_ == QUEUED; }
    void restore(bool saved) { state_=saved?RECOVERY:IDLE; fresh_=0; }
    void begin(uint32_t now) { state_=QUEUED; started_=now; fresh_=0; }
    void sent() { state_=SENT; fresh_=0; }
    void report(bool ready) { if(state_==SENT) {state_=ready?AP_READY:RECOVERY;fresh_=0;} }
    void cancelQueue() { if(queued()) {state_=RECOVERY;fresh_=0;} }
    void tick(uint32_t now) { if(queued() && now-started_>=150000UL) cancelQueue(); }
    void sample(bool valid) {
        if(!locked() || queued()) return;
        if(!valid) fresh_=0; else if(fresh_<2) ++fresh_;
    }
    bool canRelease() const { return locked() && !queued() && fresh_>=2; }
    void release() { restore(false); }
private:
    State state_=IDLE;
    uint8_t fresh_=0;
    uint32_t started_=0;
};
}
