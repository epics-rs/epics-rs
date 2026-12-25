program nullNameTest("P=nullName:")

%%#include "../testSupport.h"

/* A name that is C's null pointer, as macValueGet gives it for a macro the
 * seq line leaves out, unassigns the variable. */

double x;
assign x to "{P}x";

double a[2];
assign a to {"{P}x", "{P}x"};

char *unset;

entry { seq_test_init(9); }

ss main {
    char *p;
    state subst {
        when (pvConnected(x) && pvConnected(a[0]) && pvConnected(a[1])) {
            p = macValueGet("notGiven");
            testOk(!p, "the macro is not defined");
            testOk(pvAssignSubst(x, p) == pvStatOK, "pvAssignSubst of a null pointer");
            testOk(!pvAssigned(x), "unassigns the variable");
            testOk(pvAssignSubst(a[1], unset) == pvStatOK && !pvAssigned(a[1]),
                "an element, by an unset variable");
            testOk(pvAssigned(a[0]), "the other element stays");
            pvAssignSubst(x, "{P}x");
        } state plain
    }
    state plain {
        when (pvConnected(x)) {
            testPass("assigned again");
            testOk(pvAssign(x, p) == pvStatOK && !pvAssigned(x), "pvAssign of a null pointer");
            testOk(pvAssignSubst(x, "{notGiven}") == pvStatOK && !pvAssigned(x),
                "a text of an undefined macro alone");
            testOk(pvAssignCount() == 1, "one variable stays assigned");
        } exit
        when (delay(10.0)) {
            testFail("not connected again");
        } exit
    }
}

exit { seq_test_done(); }
