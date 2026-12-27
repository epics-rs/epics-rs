program nullConstTest("P=nullConst:")

%%#include "../testSupport.h"
%%#include <string.h>
%%#include <epicsString.h>

/* C's NULL, which no #define here gives: the generated code's headers do. */

%{
struct Held { char *p; double *d; long n; };
static char *kept = "kept";
static int is_null(const char *p) { return !p; }
static char *same(char *p) { return p; }
static long number(long n) { return n; }
}%
foreign kept;

struct Held held;
struct Held *heldp = &held;
char *unset = NULL;
char *texts[3] = {"zero", NULL, "two"};
long gone = NULL;
string s = "str";
char c[10] = "a,b";
char hole[3] = {'a', NULL, 'b'};
int i = 1;
int n;

double x[2];
assign x to {"", ""};

char *pick(int which, char *other);
char *none(void);
int length(char *p);

entry { seq_test_init(24); }

ss main {
    state constants {
        when () {
            char *p = NULL;
            void *v = NULL;
            double *d = NULL;
            char *q[2] = {s, NULL};
            char *save;
            int count = 0;
            testOk(!p && !v && !d && !unset && !gone, "initializers");
            testOk(q[0] == s && !q[1] && texts[0] && !texts[1]
                && !hole[1] && hole[2] == 'b', "elements of arrays");
            testOk(is_null(NULL) && !is_null(s) && is_null((char *)NULL), "an argument of a C function");
            testOk(number(NULL) == 0 && (long)NULL == 0, "an integer");
            testOk(!same(NULL) && same(NULL) == NULL && same(c) != NULL, "a result of one");
            testOk(strcmp(epicsStrtok_r(c, ",", &save), "a") == 0
                && strcmp(epicsStrtok_r(NULL, ",", &save), "b") == 0
                && epicsStrtok_r(NULL, ",", &save) == NULL, "of the C library");
            testOk(length(NULL) == -1 && length(s) == 3 && pick(0, NULL) == unset
                && !none() && NULL == none(), "an SNL function");
            testPass("%s %s %d %s", NULL, i ? NULL : s, n ? 1 : NULL, "last");
            p = s;
            d = &x[1];
            v = c;
            testOk(p != NULL && NULL != d && v != NULL && s != NULL && NULL != &i, "other than NULL");
            p = NULL;
            testOk(p == NULL && NULL == p && unset == NULL, "NULL again");
            d = NULL;
            v = NULL;
            testOk(d == NULL && NULL == v, "pointers of other types");
            testOk(n == NULL && i != NULL && NULL == gone, "integers");
            testOk(NULL == NULL && !(NULL != NULL) && 0 == NULL && NULL == 0, "NULL itself");
            testOk(!NULL && !(i && NULL) && (n || !NULL), "a condition");
            if (NULL) testFail("if"); else testPass("if");
            while (NULL) count++;
            for (n = 3; n != NULL; n--) count++;
            testOk(count == 3, "loops");
            testOk((n ? s : NULL) == NULL && (i ? s : NULL) == s
                && !(i ? NULL : "lit") && strcmp(n ? NULL : "lit", "lit") == 0, "a ?: of texts");
            testOk((i ? 5 : NULL) == 5 && (n ? i : NULL) == 0 && !(i ? NULL : NULL)
                && (n ? same(s) : NULL) == NULL, "a ?: of others");
            p = s;
            held.p = p;
            held.n = 5;
            testOk(held.p != NULL && heldp->d == NULL && held.n != NULL, "members");
            held.p = NULL;
            heldp->n = NULL;
            testOk(!held.p && heldp->p == NULL && !heldp->n, "assigned to members");
            testOk(kept != NULL, "a C variable");
            kept = NULL;
            testOk(kept == NULL && !kept, "assigned to one");
            testOk(pvAssign(x[0], NULL) == pvStatOK && pvAssignSubst(x[1], NULL) == pvStatOK,
                "names of channels");
            testOk(pvArrayGetComplete(x, 2, FALSE, NULL) == pvArrayPutComplete(x, 2, FALSE, 0),
                "completion flags");
        } exit
    }
}

exit { seq_test_done(); }

char *pick(int which, char *other)
{
    return which ? s : other;
}

char *none(void)
{
    return NULL;
}

int length(char *p)
{
    if (p == NULL) return -1;
    return strlen(p);
}
