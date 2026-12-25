program ownEchoTest

%%#include "../testSupport.h"

int byAction;
assign byAction to "ownEchoAction";
monitor byAction;
int byCondition;
assign byCondition to "ownEchoCondition";
monitor byCondition;
double within;
assign within to "ownEchoWithin";
monitor within;

int seen = 0;

entry {
    seq_test_init(3);
}

/* Each SYNC put here brings no monitor event, as the record's value stays
 * or changes by less than its MDEL; the next one is the other state set's. */
ss waits {
    state start {
        when (pvConnectCount() == pvAssignCount()) {
            byAction = 0;
            pvPut(byAction, SYNC);
        } state again
    }
    state again {
        when (delay(0.3)) {
            pvPut(byAction, SYNC);
        } state action
    }
    state action {
        when (byAction == 7) {
            seen = 1;
        } state condition
    }
    state condition {
        when (byCondition == 7) {
            seen = 2;
            within = 2;
        } state within
        when (pvPut(byCondition, SYNC) != pvStatOK) {
        } state condition
    }
    state within {
        when (within == 7) {
            seen = 3;
        } state done
        when (pvPut(within, SYNC) != pvStatOK) {
        } state within
    }
    state done {
        when (delay(20)) {
        } state done
    }
}

ss puts {
    state start {
        when (delay(1)) {
            byAction = 7;
            pvPut(byAction);
        } state action
    }
    state action {
        when (delay(1)) {
            testOk(seen == 1, "a put after an action's");
            byCondition = 7;
            pvPut(byCondition);
        } state condition
    }
    state condition {
        when (delay(1)) {
            testOk(seen == 2, "a put after a condition's");
            within = 7;
            pvPut(within);
        } state within
    }
    state within {
        when (delay(1)) {
            testOk(seen == 3, "a put after one within the limit");
        } exit
    }
}

exit {
    seq_test_done();
}
