#include "SensorOtaLock.h"
#include <cassert>
#include <iostream>
using ffheater::SensorOtaLock;
int main(){
 SensorOtaLock l; assert(!l.locked()); l.begin(0); assert(l.queued());
 l.sample(true); l.sample(true); assert(!l.canRelease()); l.sent(); assert(l.locked());
 l.report(true); assert(l.state()==SensorOtaLock::AP_READY);
 l.sample(true); assert(!l.canRelease()); l.sample(false); l.sample(true); assert(!l.canRelease());
 l.sample(true); assert(l.canRelease()); l.release(); assert(!l.locked());
 l.begin(100); l.tick(150099); assert(l.queued()); l.tick(150100); assert(l.state()==SensorOtaLock::RECOVERY);
 l.sample(true); l.sample(true); assert(l.canRelease());
 l.restore(true); assert(l.locked()&&!l.canRelease()); l.sample(true);l.sample(true);assert(l.canRelease());
 l.begin(0);l.cancelQueue();assert(l.locked()&&!l.queued());l.sample(true);l.sample(true);assert(l.canRelease());
 l.begin(0);l.sent();l.report(false);assert(l.state()==SensorOtaLock::RECOVERY);
 std::cout<<"PASS: child OTA lock, timeout, recovery and reboot\n";
}
