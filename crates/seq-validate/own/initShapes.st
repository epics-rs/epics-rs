program initShapesTest

%%#include "../testSupport.h"
%%#define ROW {1, 2}
%%#define ROW3 {1, 2, 3}
%%#define NONE {}
%%#define ONE 11
%%#define TEXT "text"
%%#define CHAR 'c'
%%struct arr { int n; int a[3]; };
%%#define ARR {4, {5, 6, 7}}

int rows[2][2] = {ROW, ROW, ROW};
int longer[2][2] = {ROW3, 4, 5, 6};
int inner[2][2] = {{3, ONE, 5}, {4, 7, 8}, ROW};
char texts[2][3] = {TEXT, "ab", TEXT};
char chars[2][2] = {'a', 'b', 'c', 'd', TEXT};
char braced[3] = {{'a'}, CHAR};
string strings[2] = {TEXT, "lit", TEXT};
int none[2][2] = {};
int gaps[4][2] = {{}, ROW, {}, 3};
int nones[3][2] = {NONE, ROW, NONE};
char nochars[3][5] = {{}, TEXT, NONE};
string nostrings[3] = {{}, TEXT, {}};
struct arr one = ARR;
struct arr list[3] = {{1, {2, 3}}, ARR, {8, ROW3}};
struct arr table[2][2] = {{{1, {2, 3}}, ARR}, ARR};
struct arr full[1][2] = {{{1, ROW3}, ARR, ARR}, ARR};

entry {
    seq_test_init(14);
}

ss init {
    state start {
        when () {
            testOk(rows[0][0]==1 && rows[0][1]==2 && rows[1][0]==1 && rows[1][1]==2,
                "a row too many");
            testOk(longer[0][0]==1 && longer[0][1]==2 && longer[1][0]==4 && longer[1][1]==5,
                "a row too long and a number too many");
            testOk(inner[0][0]==3 && inner[0][1]==11 && inner[1][0]==4 && inner[1][1]==7,
                "too many in inner braces");
            testOk(texts[0][0]=='t' && texts[0][2]=='x' && strcmp(texts[1], "ab")==0,
                "a text too many");
            testOk(chars[0][1]=='b' && chars[1][0]=='c' && chars[1][1]=='d',
                "a text after the last character");
            testOk(strcmp(strings[0], "text")==0 && strcmp(strings[1], "lit")==0,
                "a string too many");
            testOk(none[0][0]==0 && none[1][1]==0, "an empty list");
            testOk(gaps[0][0]==0 && gaps[0][1]==0 && gaps[1][0]==1 && gaps[1][1]==2
                && gaps[2][0]==0 && gaps[3][0]==3 && gaps[3][1]==0, "empty rows");
            testOk(nones[0][0]==0 && nones[0][1]==0 && nones[1][0]==1 && nones[1][1]==2
                && nones[2][0]==0, "foreign empty rows");
            testOk(nochars[0][0]==0 && strcmp(nochars[1], "text")==0 && nochars[2][0]==0
                && nostrings[0][0]==0 && strcmp(nostrings[1], "text")==0
                && nostrings[2][0]==0, "empty texts");
            testOk(one.n==4 && one.a[2]==7 && list[0].n==1 && list[0].a[1]==3
                && list[0].a[2]==0 && list[1].a[0]==5 && list[2].n==8 && list[2].a[2]==3,
                "structs with an array");
            testOk(table[0][0].a[1]==3 && table[0][1].n==4 && table[0][1].a[2]==7
                && table[1][0].a[1]==6 && table[1][1].n==0, "rows of them");
            testOk(full[0][0].n==1 && full[0][0].a[2]==3 && full[0][1].a[0]==5,
                "one of them too many");
            testOk(braced[0]=='a' && braced[1]=='c' && braced[2]==0,
                "a character in braces");
        } exit
    }
}

exit {
    seq_test_done();
}
