program memberCondTest

%%#include "../testSupport.h"
%%struct foo { int i; int j; double d; };
%%static int first(int *p) { return *p; }

struct foo s;
int x = 4;
double y = 0.5;
int c = 1;
int *q;
double *r;

entry {
    seq_test_init(5);
}

ss main {
    state start {
        when () {
            s.i = 9;
            s.j = 10;
            s.d = 1.5;
            q = c ? &s.i : &x;
            r = c ? &y : &s.d;
            testOk(*q == 9 && q == &s.i && *r == 0.5, "the first arm");
            c = 0;
            q = c ? &s.i : &x;
            r = c ? &y : &s.d;
            testOk(*q == 4 && q == &x && *r == 1.5, "the second arm");
            q = c ? &s.i : &s.j;
            *q = 11;
            testOk(s.j == 11 && s.i == 9, "two members");
            testOk(first(c ? &x : &s.i) == 9, "an argument");
            testOk(*(c ? &x : &s.j) == 11, "a value");
        } exit
    }
}

exit {
    seq_test_done();
}
