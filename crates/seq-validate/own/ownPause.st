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
int tickSeen;
assign tickSeen to "ownPauseTickSeen";
monitor tickSeen;
int otherSeen;
assign otherSeen to "ownPauseOtherSeen";
monitor otherSeen;
evflag flagTested;
evflag otherTested;

entry {
    seq_test_init(3);
}

/* Each test of the conditions of `flags`, `events` and `delays` brings the
 * next one, by the monitor event of their put; after some they are a tenth of
 * a second apart. What else comes meanwhile is seen at once: of 50 events,
 * each a hundredth of a second after the one before was seen, more than 5 of
 * the last 40 are seen within 0.05 s, however slow the machine. */
ss ticks {
    int events = 0;
    int soon = 0;
    state start {
        when (pvConnectCount() == pvAssignCount()) {
        } state next
    }
    state next {
        when (soon > 5 || events == 50) {
            testOk(soon > 5, "another state set's event flag");
            efSet(flagTested);
        } state done
        when (events < 50 && delay(0.01)) {
            events = events + 1;
            efSet(tick);
        } state raised
    }
    state raised {
        when (tickSeen == events) {
            if (events > 10)
                soon = soon + 1;
        } state next
        when (delay(0.05)) {
        } state late
    }
    state late {
        when (tickSeen == events) {
        } state next
    }
    state done {
        when (delay(60)) {
        } state done
    }
}

ss flags {
    state start {
        when (pvConnectCount() == pvAssignCount()) {
        } state putting
    }
    state putting {
        int n = 0;
        when (efTestAndClear(tick) && (n = n + 1, tickSeen = n, pvPut(tickSeen)) != pvStatOK) {
        } state putting
        when (pvPut(a, SYNC) != pvStatOK) {
        } state putting
    }
}

ss others {
    int events = 0;
    int soon = 0;
    state start {
        when (pvConnectCount() == pvAssignCount()) {
        } state next
    }
    state next {
        when (efTest(flagTested) && (soon > 5 || events == 50)) {
            testOk(soon > 5, "another channel's event");
            efSet(otherTested);
        } state done
        when (events < 50 && delay(0.01)) {
            events = events + 1;
            other = events;
            pvPut(other);
        } state raised
    }
    state raised {
        when (otherSeen == events) {
            if (events > 10)
                soon = soon + 1;
        } state next
        when (delay(0.05)) {
        } state late
    }
    state late {
        when (otherSeen == events) {
        } state next
    }
    state done {
        when (delay(60)) {
        } state done
    }
}

ss events {
    state start {
        when (pvConnectCount() == pvAssignCount()) {
        } state putting
    }
    state putting {
        int last = 0;
        when (other != last && (last = other, otherSeen = last, pvPut(otherSeen)) != pvStatOK) {
        } state putting
        when (pvPut(b, SYNC) != pvStatOK) {
        } state putting
    }
}

ss delays {
    state start {
        when (pvConnectCount() == pvAssignCount()) {
        } state putting
    }
    state putting {
        int soon = 0;
        double next = 1;
        when (efTest(otherTested) && (soon > 5 || delay(5))) {
            testOk(soon > 5, "the end of a delay");
        } exit
        when (delay(next) && (soon = soon + !delay(next + 0.05),
            next = next + (delay(next + 0.1) ? 0.1 : 0.03)) < 0) {
        } state putting
        when (pvPut(c, SYNC) != pvStatOK) {
        } state putting
    }
}

exit {
    seq_test_done();
}
