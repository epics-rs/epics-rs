program forScopeTest

%%#include "../testSupport.h"

int g;

int find(int limit);

entry {
    seq_test_init(7);
}

ss loops {
    state start {
        entry {
            int n = 0;
            for (g = 0; g < 2; g++) {
                int g = 7;
                n += g;
            }
            testOk(g==2 && n==14, "in an entry block: %d %d", g, n);
        }
        when (find(3)==4) {
            int i, j;
            int n = 0;

            testPass("in a function a condition calls");
            for (i = 0; i < 3; i++) {
                int i = 10;
                n += i;
            }
            testOk(i==3 && n==30, "at the end of the body: %d %d", i, n);
            n = 0;
            for (i = 0; i < 5; i++) {
                int i = n++;
                if (i % 2) continue;
                n += 10;
            }
            testOk(i==5 && n==35, "at a continue: %d %d", i, n);
            n = 0;
            for (i = 0; i < 2; i++) {
                int j;
                for (j = 0; j < 3; j++) {
                    int i = j;
                    if (i == 1) {
                        int j = 100;
                        n += j;
                        continue;
                    }
                    n += i;
                }
            }
            testOk(i==2 && n==204, "in nested loops: %d %d", i, n);
            for (i = 0, j = 10; i < j; i++, j--) {
                int i = 100, j = 0;
                n += i + j;
            }
            testOk(i==5 && j==5 && n==704, "a comma step: %d %d %d", i, j, n);
            n = 0;
            for (i = 0; ; i++) {
                int i = n++;
                if (i == 3) break;
            }
            testOk(i==3 && n==4, "without a condition: %d %d", i, n);
        } exit
    }
}

exit {
    seq_test_done();
}

int find(int limit) {
    int from, calls = 0;
    for (from = 1; ; from++) {
        int from = -1;
        calls -= from;
        if (calls > limit) return calls;
    }
}
