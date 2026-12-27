program assignReqTest

%%#include "../testSupport.h"

int x;
assign x to "assignReqSlow.A";

int synced;
assign synced to "assignReqSync.A";
int seen;
assign seen to "assignReqSync.A";
monitor seen;

evflag ended;

entry {
    seq_test_init(7);
}

ss assigner {
    state start {
        when (pvConnected(x) && pvConnected(synced)) {
            x = 1;
            testOk1(pvPut(x, ASYNC)==pvStatOK);
            testOk1(pvAssign(x, "assignReqFast")==pvStatOK);
        } state moved
    }
    state moved {
        when (pvConnected(x)) {
            x = 2;
            testOk1(pvPut(x, ASYNC)==pvStatOK);
        } state put
    }
    state put {
        when (pvPutComplete(x)) {
            testOk1(pvPut(x, SYNC, 10.0)==pvStatOK);
            x = 0;
            testOk1(pvGet(x, SYNC, 10.0)==pvStatOK);
            testOk1(x==2);
        } state unassign
    }
    state unassign {
        /* The value shows that waiter's put is pending. */
        when (seen == 1) {
            pvAssign(synced, "");
        } state wait
    }
    state wait {
        when (efTest(ended)) {
        } exit
    }
}

ss waiter {
    state start {
        when (pvConnected(synced)) {
            synced = 1;
            testOk1(pvPut(synced, SYNC, 1000.0)==pvStatDISCONN);
            efSet(ended);
        } state idle
    }
    state idle {
        when (delay(1000.0)) {
        } state idle
    }
}

exit {
    seq_test_done();
}
