program ptrForeignTest

%%#include "../testSupport.h"
%%#define ONE "one"
%%#define TWO "two"
%%#define name(i) "name" #i

char *p = ONE;
char *list[3] = {ONE, "lit", TWO};
double *d;
int i = 1;

char *pick(int which, char *other);
int length(char *text);

entry {
    seq_test_init(8);
}

ss main {
    state texts {
        when () {
            char *local = TWO;
            char *q;

            testOk(strcmp(p, "one")==0 && strcmp(local, "two")==0, "initializers");
            testOk(strcmp(list[0], "one")==0 && strcmp(list[1], "lit")==0
                && strcmp(list[2], "two")==0, "elements of an array");
            p = TWO;
            list[1] = name(1);
            testOk(p[0]=='t' && strcmp(p + 1, "wo")==0 && strcmp(list[1], "name1")==0,
                "assignments");
            p = i ? ONE : TWO;
            q = i ? NULL : ONE;
            testOk(strcmp(p, "one")==0 && !q, "a ?: of two");
            testOk(strcmp(pick(1, TWO), "one")==0 && strcmp(pick(0, TWO), "two")==0,
                "a value a function returns");
            testOk(length(ONE)==3 && length(i ? name(1) : ONE)==5, "an argument of a function");
            q = p = (char *)TWO;
            testOk(q == p && strcmp(q, "two")==0, "a cast");
            d = malloc(2 * sizeof(double));
            d[1] = 2.5;
            testOk(d != NULL && *(d + 1)==2.5, "a pointer without a type of its own");
        } exit
    }
}

exit {
    seq_test_done();
}

char *pick(int which, char *other)
{
    if (which) return ONE;
    return other;
}

int length(char *text)
{
    return strlen(text);
}
