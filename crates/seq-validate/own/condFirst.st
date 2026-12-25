program condFirstTest("P=condFirst:")

%%#include "../testSupport.h"

/* A ?: that stands first in a longer expression, where that expression is
   itself an operand of a ?:, a condition or a result. */

int a = 1;
int b;
int x;
int calls;
double d;
unsigned char uc = 8;

int plus(int k);
int call(int n);

entry { seq_test_init(8); }

ss main {
    state first {
        when ((a ? b : 1) == 1) {
            testFail("a comparison in a condition");
        } exit
        when ((a ? 1 : 0) + b) {
            d = a ? 1.5 : b ? 2 : 0;
            testOk(d == 1.5, "beside a double");
            d = b ? 1.5 : a ? 2 : 0;
            testOk(d == 2, "made a double");
            x = a ? (b ? 1 : 2) * 10 : 0;
            testOk(x == 20, "a product");
            x = a ? (b ? 1 : 2) * 10 - (a ? 3 : 4) == 17 : 5;
            testOk(x == 1, "a comparison of a difference of a product");
            d = a ? (a == 1 ? 10 : 20) : d;
            x = a ? (uc %= 3) : 5;
            testOk(d == 10 && x == 2 && uc == 2, "a variable changed in it");
            testOk(plus(1) == 2 && plus(0) == 3, "a result");
            a ? call(1) : call(10);
            b ? call(100) : (a ? call(1000) : call(10000));
            testOk(calls == 1001, "a statement");
        } state wait
    }
    state wait {
        when (delay(a ? (b ? 60 : 1) * 0.01 : 60)) {
            testPass("a delay");
        } exit
    }
}

exit { seq_test_done(); }

int plus(int k)
{
    return (k ? 1 : 2) + 1;
}

int call(int n)
{
    calls += n;
    return n;
}
