program ownAnswerTest

%%#include "../testSupport.h"

int got;
assign got to "ownAnswerGot";
evflag gotFlag;
sync got to gotFlag;
int put;
assign put to "ownAnswerPut";
evflag putFlag;
sync put to putFlag;
int seen = 1;
assign seen to "ownAnswerSeen";
monitor seen;

int n = 0;

entry {
    seq_test_init(3);
}

/* Each second condition asks each time it is tested, and what comes back is
 * in the state's mask by the first. */
ss asks {
    state start {
        when (pvConnectCount() == pvAssignCount()) {
        } state getting
    }
    state getting {
        when (efTest(gotFlag) && n < 0) {
        } state getting
        when ((n = n + 1) < 0 || pvGet(got, SYNC) != pvStatOK) {
        } state getting
        when (delay(0.5)) {
            testOk(n < 200, "a get that sets a flag");
            n = 0;
        } state putting
    }
    state putting {
        when (efTest(putFlag) && n < 0) {
        } state putting
        when ((n = n + 1) < 0 || pvPut(put, SYNC) != pvStatOK) {
        } state putting
        when (delay(0.5)) {
            testOk(n < 200, "a put that sets a flag");
            n = 0;
        } state posting
    }
    state posting {
        when (seen > 1000) {
        } state posting
        when ((n = n + 1) < 0 || pvPut(seen, SYNC) != pvStatOK) {
        } state posting
        when (delay(0.5)) {
            testOk(n < 200, "a put that is monitored");
        } exit
    }
}

exit {
    seq_test_done();
}
