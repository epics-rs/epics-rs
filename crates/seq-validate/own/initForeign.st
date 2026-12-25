program initForeignTest

%%#include "../testSupport.h"
%%#define ONE "one"
%%#define FOUR "four"
%%#define LONG "0123456789012345678901234567890123456789"
%%#define CH_A 'A'
%%#define CH_B 'B'
%%#define name(i) "name" #i
%%#define LABEL "label"
%%#define label(i) "label" #i

string s = {ONE};
string cut = LONG;
char c[4] = {ONE};
char full[4] = {FOUR};
unsigned char u[2][3] = {FOUR, ONE};
string t[4] = {ONE, "lit", name(1)};
string braced[2] = {{ONE}, {FOUR}};
char deep[2][2][5] = {{ONE, FOUR}, {ONE}};
char flat[2][2][5] = {ONE, FOUR, ONE};
char chars[2] = {CH_A, CH_B};
char wraps[3][2] = {CH_A, 'x', CH_B};
char mixed[4][3] = {CH_A, CH_B, 'c', ONE, 'd', CH_A};
char braces[4][2] = {{'x', 'y'}, CH_A, 'b', {CH_B}, {'c', 'd'}};
char inner[3][2][2] = {{{CH_A}, 'c', 'd'}, CH_B, 'e', 'f', 'g', {{'h', 'i'}, {CH_B}}};
char severity[2] = {CH_A, pvSevrMAJOR};
int numbers[2] = {CH_A, CH_B};
string later[2] = {ONE, FOUR};
assign later to {"", ""};
string own = LABEL;
char owned[6] = label(1);
string owns[3] = {LABEL, "x", label(2)};
char ownRows[3][7] = {{'a', CH_A}, LABEL, {label(3)}};
string ownPvs[2] = {LABEL, label(4)};
assign ownPvs to {"", ""};

entry {
    seq_test_init(20);
}

ss init {
    state start {
        when () {
            string local[2] = {ONE, FOUR};
            string ownLocal = label(5);

            testOk(strcmp(s, "one")==0 && s[4]==0, "a string in braces");
            testOk(cut[38]=='8', "a string too short for its text");
            testOk(strcmp(c, "one")==0, "a character array in braces");
            testOk(full[0]=='f' && full[3]=='r', "a text as long as the array");
            testOk(u[0][2]=='u' && u[1][0]=='o' && u[1][2]=='e', "rows of unsigned characters");
            testOk(strcmp(t[0], "one")==0 && strcmp(t[1], "lit")==0
                && strcmp(t[2], "name1")==0 && t[3][0]==0, "an array of strings");
            testOk(strcmp(braced[0], "one")==0 && strcmp(braced[1], "four")==0,
                "each string in braces");
            testOk(strcmp(deep[0][1], "four")==0 && strcmp(deep[1][0], "one")==0
                && deep[1][1][0]==0, "nested braces");
            testOk(strcmp(flat[0][1], "four")==0 && strcmp(flat[1][0], "one")==0
                && flat[1][1][0]==0, "no inner braces");
            testOk(chars[0]=='A' && chars[1]=='B' && numbers[0]=='A' && numbers[1]=='B',
                "characters");
            testOk(wraps[0][0]=='A' && wraps[0][1]=='x' && wraps[1][0]=='B'
                && wraps[1][1]==0 && wraps[2][0]==0, "characters of two rows");
            testOk(mixed[0][2]=='c' && mixed[1][0]=='o' && mixed[1][2]=='e'
                && mixed[2][0]=='d' && mixed[2][1]=='A' && mixed[2][2]==0 && mixed[3][0]==0,
                "rows of characters and a text");
            testOk(braces[0][1]=='y' && braces[1][0]=='A' && braces[1][1]=='b'
                && braces[2][0]=='B' && braces[2][1]==0 && braces[3][1]=='d',
                "a row in braces beside characters");
            testOk(inner[0][0][0]=='A' && inner[0][0][1]==0 && inner[0][1][0]=='c'
                && inner[0][1][1]=='d' && inner[1][0][0]=='B' && inner[1][0][1]=='e'
                && inner[1][1][1]=='g' && inner[2][0][1]=='i' && inner[2][1][0]=='B',
                "rows in braces at two depths");
            testOk(severity[0]=='A' && severity[1]==pvSevrMAJOR, "a run-time constant");
            testOk(strcmp(later[0], "one")==0 && strcmp(later[1], "four")==0,
                "a string for each PV");
            testOk(strcmp(local[0], "one")==0 && strcmp(local[1], "four")==0, "a block's");
            testOk(strcmp(own, "label")==0 && owned[0]=='l' && owned[5]=='1'
                && strcmp(ownLocal, "label5")==0, "a type of the companion's own");
            testOk(strcmp(owns[0], "label")==0 && strcmp(owns[1], "x")==0
                && strcmp(owns[2], "label2")==0 && ownRows[0][1]=='A' && ownRows[0][2]==0
                && strcmp(ownRows[1], "label")==0 && strcmp(ownRows[2], "label3")==0,
                "rows of its own type");
            testOk(strcmp(ownPvs[0], "label")==0 && strcmp(ownPvs[1], "label4")==0,
                "its own type for each PV");
        } exit
    }
}

exit {
    seq_test_done();
}
