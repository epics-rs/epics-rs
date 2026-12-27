program initTextTest

%%#include "../testSupport.h"

char less[4] = "ab";
char full[4] = "abcd";
char over[4] = "abcde";
char none[3] = "";
char inner[6] = "a\0bc";
unsigned char u[2] = "\377\200";
int8_t i8[3] = "xyz";
uint8_t u8[5] = "xyz";
char braced[4] = {"abcd"};
char paren[4] = ("wxyz");
char joined[8] = "ab" "cd";
char rows[3][4] = {"ab", "abcd", "abcde"};
char flat[2][3] = {'a', 'b', 'c', 'd'};
char mixed[2][3] = {{"abc"}, "de"};
string s = "a\0bc";
string t[2] = {{"one"}, "two"};
int one = {7};
int fewer[2][2] = {1, 2, 3};
int some[3][2] = {1, 2, {3}, 4, 5};
int cube[2][2][2] = {{1, 2, 3}, {4}};
int more[2] = {1, 2, 3};

int in_function();

entry {
    seq_test_init(17);
}

ss init {
    char ofSet[2] = "lo";
    state start {
        char ofState[3] = "sta";
        when () {
            char local[4] = "abcd";
            char zeros[4] = "\0abc";

            testOk(less[1]=='b' && less[2]==0 && less[3]==0, "a shorter text");
            testOk(full[0]=='a' && full[3]=='d', "a text as long as the array");
            testOk(over[0]=='a' && over[3]=='d', "a longer text");
            testOk(none[0]==0 && none[2]==0, "an empty text");
            testOk(inner[1]==0 && inner[2]=='b' && inner[3]=='c' && inner[4]==0,
                "a NUL inside");
            testOk(u[0]==255 && u[1]==128 && i8[2]=='z' && u8[2]=='z' && u8[3]==0,
                "other character types");
            testOk(braced[3]=='d' && paren[3]=='z' && joined[3]=='d' && joined[4]==0,
                "braces, parentheses, two literals");
            testOk(rows[0][2]==0 && rows[1][3]=='d' && rows[2][3]=='d', "an array of texts");
            testOk(flat[0][2]=='c' && flat[1][0]=='d' && flat[1][1]==0,
                "characters without inner braces");
            testOk(mixed[0][2]=='c' && mixed[1][1]=='e' && mixed[1][2]==0, "inner braces");
            testOk(s[1]==0 && s[2]=='b' && s[4]==0, "a string with a NUL inside");
            testOk(strcmp(t[0], "one")==0 && strcmp(t[1], "two")==0, "an array of strings");
            testOk(ofSet[1]=='o' && ofState[2]=='a' && local[3]=='d' && zeros[3]=='c',
                "a state set's, a state's, a block's");
            testOk(in_function()=='z', "a function's");
            testOk(one==7 && more[1]==2, "a scalar in braces, too many values");
            testOk(fewer[0][1]==2 && fewer[1][0]==3 && fewer[1][1]==0
                && cube[0][1][0]==3 && cube[1][0][0]==4 && cube[1][1][1]==0,
                "too few values");
            testOk(some[0][1]==2 && some[1][0]==3 && some[1][1]==0
                && some[2][0]==4 && some[2][1]==5, "one row in braces");
        } exit
    }
}

exit {
    seq_test_done();
}

int in_function() {
    char a[3] = "xyz";
    return a[2];
}
