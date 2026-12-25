program None

%%#include "../testSupport.h"

/* A block's variable or a parameter hides an event flag, the program or a
   name of the C code; and names Rust's prelude has. */

%%static int count = 5;
%%static int twice(int n) { return 2 * n; }

option +s;

double x;
assign x to "hiddenNames:x";
monitor x;
evflag Some;
sync x to Some;

evflag e;
evflag v;

int y;
assign y;

int add(int e, int None);
int Ok(int count);

entry {
    seq_test_init(8);
}

ss s {
    int Err = 1;
    state hide {
        when (pvConnectCount() == pvAssignCount()) {
            int e = 1, None = 2, v = 3, count = 4;
            int Some = 5, Ok = 6, Err = 7;
            e += None;
            v++;
            count *= v;
            testOk(e == 3 && None == 2 && v == 4 && count == 16,
                "variables that hide a flag, the program and a C variable");
            testOk(Some + Ok + Err == 18, "variables named as Rust's prelude");
            {
                double e = 0.5;
                e += v;
                testOk(e == 4.5, "a variable that hides a variable");
            }
        } state shown
    }
    state shown {
        when () {
            testOk(count == 5 && Err == 1, "the hidden names after the block");
            testOk(add(3, 4) == 34, "parameters that hide a flag and the program");
            testOk(Ok(8) == 16, "a parameter that hides a C variable");
            efSet(e);
            efSet(v);
            efClear(Some);
            x = 2.5;
            pvPut(x);
        } state flags
    }
    state flags {
        when (efTestAndClear(Some) && x == 2.5) {
            testOk(efTestAndClear(e) && efTest(v), "the flags");
            y = 1;
            y += count;
            testOk(y == 6, "a variable changed beside a flag named v");
        } exit
    }
}

exit {
    seq_test_done();
}

int add(int e, int None)
{
    e *= 10;
    return e + None;
}

int Ok(int count)
{
    return twice(count);
}
