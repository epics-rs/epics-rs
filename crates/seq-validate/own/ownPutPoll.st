program ownPutPollTest

%%#include "../testSupport.h"

string desc;
assign desc to "ownPutPollPassive.DESC";
int scanned;
assign scanned to "ownPutPollScanned";
int passive;
assign passive to "ownPutPollPassive";
int slow;
assign slow to "ownPutPollSlow.A";

int plain = 0;
int descPuts = 0;
int scannedPuts = 0;
int passivePuts = 0;
int slowPuts = 0;
int descSeen = 0;
int scannedSeen = 0;
int passiveSeen = 0;
evflag polled;

entry {
    seq_test_init(7);
}

/* Nothing but the answer of its own put wakes any of the three. */
ss descs {
    state start {
        when (pvConnectCount() == pvAssignCount()) {
        } state putting
    }
    state putting {
        when ((descPuts = descPuts + 1) > 0 && pvPut(desc, SYNC) == pvStatOK && plain == 3) {
            descSeen = 1;
        } state done
    }
    state done {
        when (delay(20)) {
        } state done
    }
}

ss scans {
    state start {
        when (pvConnectCount() == pvAssignCount()) {
        } state putting
    }
    state putting {
        when ((scannedPuts = scannedPuts + 1) > 0 && pvPut(scanned, SYNC) == pvStatOK && plain == 3) {
            scannedSeen = 1;
        } state done
    }
    state done {
        when (delay(20)) {
        } state done
    }
}

ss passives {
    state start {
        when (pvConnectCount() == pvAssignCount()) {
        } state putting
    }
    state putting {
        when ((passivePuts = passivePuts + 1) > 0 && pvPut(passive, SYNC) == pvStatOK && plain == 3) {
            passiveSeen = 1;
        } state done
    }
    state done {
        when (delay(20)) {
        } state done
    }
}

/* The wait took the answer of this one, as over CA. It is put when the three
   are judged: a put is answered in its call only while no callback waits, and
   this one's record makes some. */
ss slows {
    state start {
        when (efTest(polled)) {
        } state putting
    }
    state putting {
        when ((slowPuts = slowPuts + 1) > 0 && pvPut(slow, SYNC) != pvStatOK) {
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
        } state judge
    }
    state judge {
        when (delay(1)) {
            testOk(descSeen, "a condition that puts a field sees a variable");
            testOk(scannedSeen, "a condition that puts a scanned record sees one");
            testOk(passiveSeen, "a condition that puts a passive record sees one");
            testOk(descPuts < 60, "the field is not put without end");
            testOk(scannedPuts < 60, "nor the scanned record");
            testOk(passivePuts < 60, "nor the passive one");
            efSet(polled);
        } state judgeSlow
    }
    state judgeSlow {
        when (delay(1)) {
            testOk(slowPuts == 1, "a record that answers later is put once");
        } exit
    }
}

exit {
    seq_test_done();
}
