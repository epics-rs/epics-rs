program assignMonitorTest

%%#include "../testSupport.h"

int x;
assign x to "assignMonitorA";

evflag finished;

entry {
    seq_test_init(2);
}

ss monitors {
    int refused = 0;
    state run {
        when (efTestAndClear(finished)) {
            testOk(refused == 0, "every monitor call is taken");
            pvStopMonitor(x);
            x = 0;
            pvMonitor(x);
        } state check
        when (delay(0.0)) {
            int i;
            for (i = 0; i < 100; i++) {
                if (pvMonitor(x) != pvStatOK) refused++;
                if (pvStopMonitor(x) != pvStatOK) refused++;
            }
        } state run
    }
    state check {
        when (x == 7) {
            testPass("the last one holds for the pv assigned last");
        } exit
        when (delay(5.0)) {
            testFail("the last one holds for the pv assigned last");
        } exit
    }
}

ss assigns {
    int rounds = 0;
    state run {
        when (rounds == 100) {
            efSet(finished);
        } state idle
        when (delay(0.0)) {
            int i;
            for (i = 0; i < 20; i++) {
                pvAssign(x, "assignMonitorB");
                pvAssign(x, "assignMonitorA");
            }
            rounds++;
        } state run
    }
    state idle {
        when (delay(1000.0)) {
        } state idle
    }
}

exit {
    seq_test_done();
}
