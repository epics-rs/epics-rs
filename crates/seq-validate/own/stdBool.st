program stdBoolTest

%%#include "../testSupport.h"
%%#include <stdbool.h>
%%static int inverse(bool b) { return !b; }
%%static int negated(int i) { return -i; }
%%struct mode { int on; };

int x = true;
int list[3] = {false, true, 7};
char c[2] = {true};
double d;
struct mode mode = {!0};

entry {
    seq_test_init(7);
}

ss main {
    state start {
        when (false) {
            testFail("when (false)");
        } exit
        when (true) {
            testOk(x == 1 && list[0] == 0 && list[1] == 1 && c[0] == 1 && c[1] == 0,
                "initializers");
            x = false;
            d = true;
            testOk(x == 0 && d == 1.0, "assignments");
            x = true + true * 2;
            testOk(x == 3 && !false == true && (x > 1) == true && x > true, "operands");
            d = x ? true : 2.5;
            x = x == 4 ? 5 : false;
            testOk(d == 1.0 && x == 0, "arms of a ?:");
            testOk(inverse(true) == 0 && inverse(false) == 1, "arguments");
            testOk(negated(!0) == -1 && negated(!"text") == 0 && negated((x = 0, !0)) == -1
                && inverse((x = 0, true)) == 0 && mode.on == 1, "integers");
            while (true) {
                if (x++ == 3) break;
            }
            testOk(x == 4, "a loop");
        } exit
    }
}

exit {
    seq_test_done();
}
