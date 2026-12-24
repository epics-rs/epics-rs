#ifdef SAFE
program ownPauseSafeTest
option +s;
#else
program ownPauseTest
#endif

%%#include "../testSupport.h"

int a;
assign a to "ownPauseA";
monitor a;
int b;
assign b to "ownPauseB";
monitor b;
int c;
assign c to "ownPauseC";
monitor c;
int other;
assign other to "ownPauseOther";
monitor other;
evflag tick;

entry {
    seq_test_init(3);
}

ss ticks {
    state tick {
        when (delay(0.01)) {
            efSet(tick);
            other = other + 1;
            pvPut(other);
        } state tick
    }
}

/* Each test of these conditions brings the next one, by the monitor event of
 * the put; after some they are a tenth of a second apart, at most 30 in all.
 * What else comes meanwhile is seen at once, 100 times a second. */
ss flags {
    state start {
        when (pvConnectCount() == pvAssignCount()) {
        } state putting
    }
    state putting {
        int n = 0;
        when (delay(2)) {
            testOk(n > 60, "another state set's event flag");
        } state done
        when (efTestAndClear(tick) && (n = n + 1) < 0) {
        } state putting
        when (pvPut(a, SYNC) != pvStatOK) {
        } state putting
    }
    state done {
        when (delay(20)) {
        } state done
    }
}

ss events {
    state start {
        when (pvConnectCount() == pvAssignCount()) {
        } state putting
    }
    state putting {
        int n = 0;
        int last = 0;
        when (delay(2.5)) {
            testOk(n > 60, "another channel's event");
        } state done
        when (other != last && (last = other, n = n + 1) < 0) {
        } state putting
        when (pvPut(b, SYNC) != pvStatOK) {
        } state putting
    }
    state done {
        when (delay(20)) {
        } state done
    }
}

ss delays {
    state start {
        when (pvConnectCount() == pvAssignCount()) {
        } state putting
    }
    state putting {
        int n = 0;
        double next = 0;
        when (delay(3)) {
            testOk(n > 60, "the end of a delay");
        } exit
        when (delay(next) && (n = n + 1, next = next + (delay(next + 0.1) ? 0.1 : 0.01)) < 0) {
        } state putting
        when (delay(next) && next < 0) {
        } state putting
        when (pvPut(c, SYNC) != pvStatOK) {
        } state putting
    }
}

exit {
    seq_test_done();
}
