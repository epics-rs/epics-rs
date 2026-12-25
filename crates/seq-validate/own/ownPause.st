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
evflag flagsBusy;
evflag tick;
evflag ticksDone;
evflag eventsBusy;
evflag otherUnseen;
evflag othersDone;

entry {
    seq_test_init(3);
}

/* Each test of the conditions of `flags`, `events` and `delays` brings the
 * next one, by the monitor event of their put; after some they are a tenth of
 * a second apart. What else comes in between is seen at once: of 50 events,
 * each raised when that put has returned, more than 5 of the last 40 are seen
 * within 0.05 s, however long the puts take. While a flag is not cleared, its
 * state set is woken again: in C the wait of a put takes the wake-up of what
 * comes in it. */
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
            efSet(ticksDone);
        } state done
        when (!efTest(flagsBusy)) {
            events = events + 1;
            efSet(tick);
        } state raised
        when (delay(0.01)) {
            efSet(flagsBusy);
        } state next
    }
    state raised {
        when (delay(0.05)) {
            if (events > 10 && !efTest(tick))
                soon = soon + 1;
        } state seen
    }
    state seen {
        when (!efTest(tick)) {
            efSet(flagsBusy);
        } state next
        when (delay(0.01)) {
            efSet(tick);
        } state seen
    }
    state done {
        when (delay(60)) {
        } state done
    }
}

ss flags {
    state start {
        when (pvConnectCount() == pvAssignCount()) {
        } state testing
    }
    state testing {
        when (efTestAndClear(tick) && FALSE) {
        } state testing
        when (pvPut(a, SYNC) != pvStatOK || (efTestAndClear(flagsBusy) && FALSE)) {
        } state testing
    }
}

ss others {
    int events = 0;
    int soon = 0;
    state start {
        when (pvConnectCount() == pvAssignCount()) {
            efSet(otherUnseen);
        } state next
    }
    state next {
        when (efTest(ticksDone) && (soon > 5 || events == 50)) {
            testOk(soon > 5, "another channel's event");
            efSet(othersDone);
        } state done
        when (events < 50 && !efTest(eventsBusy)) {
            events = events + 1;
            other = events;
            pvPut(other);
        } state raised
        when (delay(0.01)) {
            efSet(eventsBusy);
        } state next
    }
    state raised {
        when (delay(0.05)) {
            if (events > 10 && !efTest(otherUnseen))
                soon = soon + 1;
        } state seen
    }
    state seen {
        when (!efTest(otherUnseen)) {
            efSet(otherUnseen);
            efSet(eventsBusy);
        } state next
        when (delay(0.01)) {
            efSet(eventsBusy);
        } state seen
    }
    state done {
        when (delay(60)) {
        } state done
    }
}

ss events {
    state start {
        when (pvConnectCount() == pvAssignCount()) {
        } state testing
    }
    state testing {
        int last = 0;
        when (other != last && (last = other, efTestAndClear(otherUnseen), FALSE)) {
        } state testing
        when (pvPut(b, SYNC) != pvStatOK || (efTestAndClear(eventsBusy) && FALSE)) {
        } state testing
    }
}

/* `end` becomes the first of its steps of 0.04 s that is still to come. */
#define skip(steps) end = end + (delay(end + (steps - 1) * 0.04) ? steps * 0.04 : 0)

ss delays {
    state start {
        when (pvConnectCount() == pvAssignCount()) {
        } state testing
    }
    state testing {
        int ends = 0;
        int soon = 0;
        double end = 1;
        when (efTest(othersDone) && (soon > 5 || ends >= 50)) {
            testOk(soon > 5, "the end of a delay");
        } exit
        when (delay(end) && (ends = ends + 1, soon = soon + !delay(end + 0.05), FALSE)) {
        } state testing
        when (pvPut(c, SYNC) != pvStatOK
            || (skip(16), skip(8), skip(4), skip(2), skip(1), delay(end), FALSE)) {
        } state testing
    }
}

exit {
    seq_test_done();
}
