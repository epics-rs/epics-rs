program ownBeatTest

%%#include "../testSupport.h"

int beat;
assign beat to "ownBeatBeat";
monitor beat;
int polled;
assign polled to "ownBeatPolled";
int put = 6;
assign put to "ownBeatPolled";

int plain = 0;
int asked = 0;
int after = 0;
int polls = 0;

entry {
    seq_test_init(3);
}

/* The monitor event, whose value never changes, is all that wakes the first
 * two, and nothing but its own answer wakes the third. */
ss asks {
    state start {
        when (pvConnectCount() == pvAssignCount()) {
        } state asking
    }
    state asking {
        when (pvGet(beat, SYNC) == pvStatOK && plain == 3) {
            asked = 1;
        } state done
    }
    state done {
        when (delay(20)) {
        } state done
    }
}

ss follows {
    state start {
        when (pvConnectCount() == pvAssignCount()) {
        } state asking
    }
    state asking {
        when (pvGet(beat, SYNC) == pvStatOK) {
        } state waiting
    }
    state waiting {
        when (beat > 5 && plain == 3) {
            after = 1;
        } state done
    }
    state done {
        when (delay(20)) {
        } state done
    }
}

ss polling {
    state start {
        when (pvConnectCount() == pvAssignCount()) {
        } state polling
    }
    state polling {
        when (pvGet(polled, SYNC) == pvStatOK && polled > 5) {
            polls = 1;
        } state done
    }
    state done {
        when (delay(20)) {
        } state done
    }
}

ss sets {
    state start {
        when (delay(1)) {
            plain = 3;
            pvPut(put);
        } state judge
    }
    state judge {
        when (delay(1)) {
            testOk(asked, "a condition that gets sees a variable at the next event");
            testOk(after, "the state after it sees one");
            testOk(polls, "a condition that gets sees another's put");
        } exit
    }
}

exit {
    seq_test_done();
}
