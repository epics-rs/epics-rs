program initRowsTest

%%#include "../testSupport.h"
%%#define ROW {1, 2}
%%#define LONG_ROW {1.9, 2.5, 3}
%%#define MAC {1, 0, 3, 4, 5, 255}
%%#define MAT {{1, 2}, {3, 4}}
%%#define ONE 11
%%#define TEXT "text"
%%struct pt { int x; double y; };
%%#define PT {5, 6.5}
%%enum color { RED, GREEN, BLUE };

int m[2][2] = {ROW, ROW};
int whole[2][2] = MAT;
int part[3][2] = {ROW, 3, 4};
int after[3][2] = {3, 4, ROW, {5}};
int ones[2][2] = {ONE, 12, ONE};
int deep[2][2][2] = {MAT, {ROW, ROW}};
int flat[2][2][2] = {{ROW, 3}, {ONE}};
double d[2][3] = {LONG_ROW, 1};
short h[2][4] = {LONG_ROW, ROW};
int one[2] = ROW;
unsigned char mac[6] = MAC;
unsigned char wide[8] = MAC;
unsigned char macs[2][6] = {MAC, MAC};
char mixed[3][5] = {TEXT, ROW, 'a'};
struct pt points[2][2] = {{PT, PT}, {PT}};
int colors[2][2] = {BLUE, GREEN, 1, RED};
int framed[2][2] = {{BLUE, 1}, GREEN, 5};
unsigned short second[2][3] = {1, BLUE};
char marks[2] = {GREEN, BLUE};
char squares[2][2] = {{'a', GREEN}, BLUE, 'b'};
int later[2][2] = {ROW, ROW};
assign later to {"", ""};

entry {
    seq_test_init(17);
}

ss init {
    state start {
        when () {
            int local[2][2] = {ROW, ONE};

            testOk(m[0][0]==1 && m[0][1]==2 && m[1][0]==1 && m[1][1]==2, "two rows");
            testOk(whole[0][0]==1 && whole[0][1]==2 && whole[1][0]==3 && whole[1][1]==4,
                "a whole array");
            testOk(part[0][1]==2 && part[1][0]==3 && part[1][1]==4 && part[2][0]==0,
                "elements after a row");
            testOk(after[0][1]==4 && after[1][0]==1 && after[1][1]==2 && after[2][0]==5
                && after[2][1]==0, "a row after elements");
            testOk(ones[0][0]==11 && ones[0][1]==12 && ones[1][0]==11 && ones[1][1]==0,
                "elements");
            testOk(deep[0][0][1]==2 && deep[0][1][0]==3 && deep[1][0][0]==1 && deep[1][1][1]==2,
                "rows of rows");
            testOk(flat[0][0][1]==2 && flat[0][1][0]==3 && flat[0][1][1]==0
                && flat[1][0][0]==11 && flat[1][0][1]==0, "a row in braces");
            testOk(d[0][0]==1.9 && d[0][1]==2.5 && d[0][2]==3 && d[1][0]==1 && d[1][1]==0,
                "numbers of a double");
            testOk(h[0][0]==1 && h[0][1]==2 && h[0][2]==3 && h[0][3]==0 && h[1][1]==2
                && h[1][2]==0, "rows shorter than the array's");
            testOk(one[0]==1 && one[1]==2 && local[0][1]==2 && local[1][0]==11
                && local[1][1]==0, "a block's");
            testOk(mac[0]==1 && mac[1]==0 && mac[2]==3 && mac[5]==255, "characters");
            testOk(wide[5]==255 && wide[6]==0 && macs[0][5]==255 && macs[1][1]==0
                && macs[1][2]==3, "rows of characters");
            testOk(strcmp(mixed[0], "text")==0 && mixed[1][0]==1 && mixed[1][1]==2
                && mixed[1][2]==0 && mixed[2][0]=='a', "a text beside characters");
            testOk(points[0][0].x==5 && points[0][1].y==6.5 && points[1][0].y==6.5
                && points[1][1].x==0, "structs");
            testOk(later[0][1]==2 && later[1][0]==1 && later[1][1]==2, "a row for each PV");
            testOk(colors[0][0]==2 && colors[0][1]==1 && colors[1][0]==1 && colors[1][1]==0
                && framed[0][0]==2 && framed[1][0]==1 && framed[1][1]==5
                && second[0][0]==1 && second[0][1]==2 && second[1][0]==0,
                "constants of an enum");
            testOk(marks[0]==1 && marks[1]==2 && squares[0][1]==1 && squares[1][0]==2
                && squares[1][1]=='b', "characters of an enum");
        } exit
    }
}

exit {
    seq_test_done();
}
