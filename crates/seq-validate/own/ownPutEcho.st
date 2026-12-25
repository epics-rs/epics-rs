program ownPutEchoTest

%%#include "../testSupport.h"

int put;
assign put to "ownPutEchoBoth";
int both;
assign both to "ownPutEchoBoth";
monitor both;
int source;
assign source to "ownPutEchoSource";
int target;
assign target to "ownPutEchoTarget";
monitor target;
int other;
assign other to "ownPutEchoOther";
monitor other;
int start = 7;
assign start to "ownPutEchoOther";

int bothPuts = 0;
int sourcePuts = 0;
evflag bothSeen;
evflag targetSeen;

entry {
    seq_test_init(4);
}

/* Each put changes a monitored variable that its own condition reads. */
ss boths {
    state start {
        when (pvConnectCount() == pvAssignCount()) {
        } state putting
    }
    state putting {
        when ((bothPuts = bothPuts + 1, put = bothPuts, pvPut(put, SYNC)) == pvStatOK && (both == -1 || other == 7)) {
            efSet(bothSeen);
        } state done
    }
    state done {
        when (delay(20)) {
        } state done
    }
}

ss targets {
    state start {
        when (pvConnectCount() == pvAssignCount()) {
        } state putting
    }
    state putting {
        when ((sourcePuts = sourcePuts + 1, pvPut(source, SYNC)) == pvStatOK && (target == -1 || other == 7)) {
            efSet(targetSeen);
        } state done
    }
    state done {
        when (delay(20)) {
        } state done
    }
}

ss sets {
    state start {
        when (pvConnectCount() == pvAssignCount() && delay(1)) {
            testOk(bothPuts < 100, "a put is not made again without end by its value");
            testOk(sourcePuts < 100, "nor by what its record's forward link changes");
            pvPut(start);
        } state judge
    }
    state judge {
        when (efTest(bothSeen) && efTest(targetSeen) || delay(10)) {
            testOk(efTest(bothSeen), "the first condition sees another's put");
            testOk(efTest(targetSeen), "the second one too");
        } exit
    }
}

exit {
    seq_test_done();
}
