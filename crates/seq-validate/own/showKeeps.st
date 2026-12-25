program showKeepsTest

option +s;

%%#include "../testSupport.h"

int n;
assign n to "showKeeps1";

entry {
    seq_test_init(2);
}

ss count {
    state start {
        when (pvConnectCount()==1) {
            n = 5;
        } state put
    }
    state put {
        when (delay(1.0)) {
            testDiag("n as set by this state set: %d", n);
            testOk1(n==5);
            pvPut(n, SYNC);
            n = 0;
            pvGet(n, SYNC);
            testDiag("the record after pvPut(n): %d", n);
            testOk1(n==5);
        } exit
    }
}

ss shell {
    state start {
        when (delay(0.5)) {
            seqShow(epicsThreadGetIdSelf());
        } state idle
    }
    state idle {
        when (delay(1000.0)) {
        } exit
    }
}

exit {
    seq_test_done();
}
