program flushQueueTest

%%#include "../testSupport.h"

/* An event that comes in while a state set flushes the queue is flushed, or
 * its event flag stays set. */

int x;
assign x to "flushQueue:x";
monitor x;
evflag ef;
syncq x to ef 10;

/* Told of each event after x. */
int after;
assign after to "flushQueue:x";
monitor after;
evflag came;
sync after to came;

int y;
assign y to "flushQueue:x";
evflag go;

entry { seq_test_init(2); }

ss reader {
    int n = 0;
    int clear = 0;
    int empty = 0;
    state flush {
        when (n == 3000) {
            testOk(clear == 0, "every element left has its flag set");
            testOk(empty == 0, "no flag is set without an element");
        } state done
        when (delay(n ? 0.0 : 0.2)) {
            pvFlushQ(x);
            efClear(came);
            efSet(go);
            while (!efTest(came)) pvFlushQ(x);
            if (efTest(ef)) {
                if (!pvGetQ(x)) empty++;
            } else {
                if (pvGetQ(x)) clear++;
            }
            n++;
        } state flush
    }
    state done {
        when () {
        } exit
    }
}

ss writer {
    state wait {
        when (efTestAndClear(go)) {
            y++;
            pvPut(y);
        } state wait
    }
}

exit { seq_test_done(); }
