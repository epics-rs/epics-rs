program fn

%%#include "../testSupport.h"

/* Names C allows and Rust keeps for itself, as each kind of name. */

%%struct impl { int match; double self; };
%%static int loop[2] = {5, 6};

option +s;

int abstract = 1, as = 2, async = 3, await = 4, become = 5, box = 6, crate = 7;
int dyn = 8, final = 9, gen = 10, let = 11, macro = 12, match = 13, mod = 14;
int mut = 15, override = 16, priv = 17, pub = 18, self = 19, Self = 20;
int super = 21, trait = 22, try = 23, unsafe = 24, unsized = 25, use = 26;
int virtual = 27, where = 28, yield = 29, _ = 30;

double type;
assign type to "rustNames:type";
monitor type;
evflag move;
sync type to move;

int ref[2];
assign ref to {"rustNames:ref0", "rustNames:ref1"};

struct impl s;

int in(int where, int self);

entry {
    seq_test_init(10);
}

ss dyn {
    int impl = 40;
    int crate = 41;
    state in {
        int impl = 42;
        when (pvConnectCount() == pvAssignCount()) {
            testOk(abstract + as + async + await + become + box == 21, "program variables");
            testOk(dyn + final + gen + let + macro + match + mod == 77, "program variables");
            testOk(mut + override + priv + pub + self + Self == 105, "program variables");
            testOk(super + trait + try + unsafe + unsized + use == 141, "program variables");
            testOk(virtual + where + yield + _ == 114, "program variables");
            testOk(impl == 42 && crate == 41, "variables of a state and of a state set");
            efClear(move);
            type = 2.5;
            pvPut(type);
            ref[1] = 7;
            pvPut(ref[1], SYNC);
        } state loop
    }
    state loop {
        when (efTestAndClear(move) && type == 2.5) {
            int type = 43, super = 44;
            type++;
            super += type;
            testOk(type == 44 && super == 88, "variables of a block: %d %d", type, super);
            ref[1] = 0;
            pvGet(ref[1], SYNC);
            testOk(ref[1] == 7, "an element of an assigned array");
            s.match = 3;
            s.self = 0.5;
            s.match += loop[1];
            testOk(s.match == 9 && s.self == 0.5, "members of a C struct, an array of C");
            testOk(in(6, 7) == 67, "a function and its parameters: %d", in(6, 7));
        } exit
    }
}

exit {
    seq_test_done();
}

int in(int where, int self)
{
    where *= 10;
    return where + self;
}
