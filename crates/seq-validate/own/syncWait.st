program syncWaitTest

%%#include "../testSupport.h"

int v;
assign v to "syncWaitV";
monitor v;
int post;
assign post to "syncWaitV";
int slow;
assign slow to "syncWaitSlow.A";

evflag begun;
evflag raised;
int stage = 1;

entry {
    seq_test_init(4);
}

ss waiter {
    state init {
        when (pvConnected(v) && pvConnected(post) && pvConnected(slow)) {
            efSet(begun);
        } state value
    }
    state value {
        when (v > 5) {
            testPass("a monitor event that came during the put");
            stage = 2;
            efSet(begun);
        } state flag
        when (pvPut(slow, SYNC, 10.0) != pvStatOK) {
            testFail("pvPut");
        } state flag
    }
    state flag {
        when (efTestAndClear(raised)) {
            testPass("an event flag set during the put");
        } state timer
        when (pvPut(slow, SYNC, 10.0) != pvStatOK) {
            testFail("pvPut");
        } state timer
    }
    state timer {
        when (delay(0.2)) {
            testPass("a delay that ended during the put");
            stage = 3;
            efSet(begun);
        } state stop
        when (pvPut(slow, SYNC, 10.0) != pvStatOK) {
            testFail("pvPut");
        } state stop
    }
    state stop {
        when (pvPut(slow, SYNC, 10.0) != pvStatOK) {
            testFail("pvPut");
        } state stop
    }
}

ss events {
    state idle {
        when (efTestAndClear(begun)) {
        } state during
    }
    state during {
        when (delay(0.2) && stage == 1) {
            post = 10;
            pvPut(post);
        } state idle
        when (delay(0.2) && stage == 2) {
            efSet(raised);
        } state idle
        when (delay(0.2)) {
            seqStop(epicsThreadGetIdSelf());
        } state idle
    }
}

exit {
    testPass("a stop that came during the put");
    seq_test_done();
}
