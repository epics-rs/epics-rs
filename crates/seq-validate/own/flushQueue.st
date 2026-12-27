program flushQueueTest

%%#include "../testSupport.h"
%%#include <sched.h>
%%#include <time.h>
%{
static int yield_us(void)
{
    struct timespec a, b;
    clock_gettime(CLOCK_MONOTONIC, &a);
    sched_yield();
    clock_gettime(CLOCK_MONOTONIC, &b);
    return (b.tv_sec - a.tv_sec) * 1000000 + (b.tv_nsec - a.tv_nsec) / 1000;
}
}%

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

int n = 0;

entry { seq_test_init(2); }

ss reader {
    int clear = 0;
    int empty = 0;
    state flush {
        /* The delays count from the first round. A machine too slow for 3000
         * of them in 5 s switches threads within a flush far more often: 15
         * rounds show there what a fast one shows in 3000. */
        option -t;
        when (n == 3000 || (n >= 15 && delay(5.0))) {
            testDiag("%d rounds, a yield takes %d us", n, yield_us());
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

/* Tells a slow run from one that stands still. A round is four to seven
 * yields; one far slower than that waits for something else. */
ss clock {
    state tick {
        when (delay(1.0)) {
            testDiag("%d rounds, a yield takes %d us", n, yield_us());
        } state tick
    }
}

exit { seq_test_done(); }
