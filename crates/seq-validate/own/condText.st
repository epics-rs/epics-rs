program condTextTest("P=condText:")

%%#include "../testSupport.h"

/* The two texts of a ?: may be a string, a character array, a literal or a
   pointer, and a null pointer beside any of them. */

string s = "str";
string sa[2] = {"sa0", "sa1"};
char c[10] = "chars";
char c5[5] = "five";
char *p = "ptr";
char *unset;
int r[3] = {1, 2, 3};
int r5[5] = {4, 5, 6, 7, 8};
int i = 1;
int n;

double x;
assign x to "";

char *pick(int which, char *other);

entry { seq_test_init(20); }

ss main {
    string t;
    state texts {
        when () {
            char b[6];
            string bs;
            char *q = i ? s : c;
            strcpy(b, "block");
            strcpy(bs, "text");
            testPass("%s %s", i ? s : "lit", n ? s : "lit");
            testPass("%s %s", i ? "lit" : c, n ? "lit" : c);
            testPass("%s %s", i ? c : s, n ? c : s);
            testPass("%s %s", i ? c : c5, n ? c : c5);
            testPass("%s %s", i ? p : s, n ? p : s);
            testPass("%s %s", i ? sa[n] : "lit", n ? "lit" : sa[i]);
            testPass("%s %s", i ? b : "lit", n ? b : bs);
            testPass("%s %s %s", i ? n ? s : c : "lit",
                n ? s : i ? p : "lit", n ? s : n ? "neg" : "zero");
            testPass("%s %s", i ? &s[1] : &c[1], n ? s : c + 2);
            testOk(strcmp(n ? "" : "\260C", "\260C") == 0
                && strcmp(i ? "\260C" : s, n ? s : "\260C") == 0,
                "a literal that is not UTF-8");

            testOk(q == s && strcmp(q, "str") == 0, "an initializer");
            q = n ? s : c;
            testOk(q == c && q != s, "an assignment");
            q = i ? "lit" : sa[0];
            testOk(strcmp(q, "lit") == 0, "an assignment of a literal");
            strcpy(t, n ? s : sa[1]);
            testOk(strcmp(t, "sa1") == 0 && strlen(i ? c5 : "x") == 4
                && strcmp(i ? s : c, i ? "str" : s) == 0, "arguments of C functions");
            testOk((n ? s : c)[1] == 'h' && *(n ? "lit" : p) == 'p', "a character");
            *(n ? s : c) = 'C';
            testOk(strcmp(c, "Chars") == 0, "a write through it");
            q = n ? s : 0;
            testOk(!q && !(n ? c : unset) && (i ? c : 0) == c, "a null pointer");
            testOk(strcmp(pick(1, n ? "lit" : c5), "five") == 0
                && pick(0, s) == p, "an argument and a result of an SNL function");
            testOk((i ? r : r5)[2] == 3 && *(n ? r : r5) == 4, "arrays of numbers");
            testOk(pvAssign(x, i ? "" : s) == pvStatOK
                && pvAssignSubst(x, n ? s : "") == pvStatOK && !pvAssigned(x),
                "a name of a channel");
        } exit
    }
}

exit { seq_test_done(); }

char *pick(int which, char *other)
{
    return which ? other : p;
}
