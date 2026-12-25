program ownAnswerTest

%%#include "../testSupport.h"

int got;
assign got to "ownAnswerGot";
evflag gotFlag;
sync got to gotFlag;
int put;
assign put to "ownAnswerPut";
evflag putFlag;
sync put to putFlag;
int seen = 1;
assign seen to "ownAnswerSeen";
monitor seen;
double same;
assign same to "ownAnswerSame";
double limited;
assign limited to "ownAnswerLimited";
monitor limited;
double nanPut;
assign nanPut to "ownAnswerNan";
monitor nanPut;
double nanGot;
assign nanGot to "ownAnswerNan";
double news;
assign news to "ownAnswerNews";
double alarmed = 3;
assign alarmed to "ownAnswerAlarmed";

int n = 0;
double zero = 0;

entry {
    seq_test_init(11);
}

/* Each second condition asks each time it is tested, and what comes back is
 * in the state's mask by the first. A get answered in process may ask again
 * after 1 ms. */
ss asks {
    state start {
        when (pvConnectCount() == pvAssignCount()) {
        } state getting
    }
    state getting {
        when (efTest(gotFlag) && n < 0) {
        } state getting
        when ((n = n + 1) < 0 || pvGet(got, SYNC) != pvStatOK) {
        } state getting
        when (delay(0.5)) {
            testOk(n < 600, "a get that sets a flag");
            n = 0;
        } state putting
    }
    state putting {
        when (efTest(putFlag) && n < 0) {
        } state putting
        when ((n = n + 1) < 0 || pvPut(put, SYNC) != pvStatOK) {
        } state putting
        when (delay(0.5)) {
            testOk(n < 200, "a put that sets a flag");
            n = 0;
        } state posting
    }
    state posting {
        when (seen > 1000) {
        } state posting
        when ((n = n + 1) < 0 || pvPut(seen, SYNC) != pvStatOK) {
        } state posting
        when (delay(0.5)) {
            testOk(n < 200, "a put that is monitored");
            n = 0;
        } state polling
    }
    state polling {
        when (same > 1000) {
        } state polling
        when ((n = n + 1) < 0 || pvGet(same, SYNC) != pvStatOK) {
        } state polling
        when (delay(0.5)) {
            testOk(n < 600, "a get of the value there");
            n = 0;
        } state limiting
    }
    state limiting {
        when (limited > 1000) {
        } state limiting
        when ((n = n + 1) < 0 || (limited = 20) < 0 || pvPut(limited, SYNC) != pvStatOK) {
        } state limiting
        when (delay(0.5)) {
            testOk(n < 200, "a put past the limit");
            n = 0;
        } state puttingNan
    }
    state puttingNan {
        when (nanPut > 1000) {
        } state puttingNan
        when ((n = n + 1) < 0 || (nanPut = zero / zero) < 0 || pvPut(nanPut, SYNC) != pvStatOK) {
        } state puttingNan
        when (delay(0.5)) {
            testOk(n < 200, "a NaN put");
            n = 0;
        } state gettingNan
    }
    state gettingNan {
        when (nanGot > 1000) {
        } state gettingNan
        when ((n = n + 1) < 0 || pvGet(nanGot, SYNC) != pvStatOK) {
        } state gettingNan
        when (delay(0.5)) {
            testOk(n < 600, "a NaN got");
            n = 0;
            efClear(gotFlag);
        } state newFlag
    }
    state newFlag {
        when (delay(5)) {
            testFail("a get's flag, tested before it");
            efClear(putFlag);
        } state newPutFlag
        when (efTestAndClear(gotFlag)) {
            testPass("a get's flag, tested before it");
            efClear(putFlag);
        } state newPutFlag
        when (pvGet(got, SYNC) != pvStatOK) {
        } state newFlag
    }
    state newPutFlag {
        when (delay(5)) {
            testFail("a put's flag, tested before it");
        } state newValue
        when (efTestAndClear(putFlag)) {
            testPass("a put's flag, tested before it");
        } state newValue
        when (pvPut(put, SYNC) != pvStatOK) {
        } state newPutFlag
    }
    state newValue {
        when (delay(5)) {
            testFail("a get's value, tested before it");
        } state newAlarm
        when (news > 2) {
            testPass("a get's value, tested before it");
        } state newAlarm
        when (pvGet(news, SYNC) != pvStatOK) {
        } state newValue
    }
    state newAlarm {
        when (delay(5)) {
            testFail("a get's alarm, tested before it");
        } exit
        when (alarmed > 2 && pvSeverity(alarmed) == pvSevrMAJOR) {
            testPass("a get's alarm, tested before it");
        } exit
        when (pvGet(alarmed, SYNC) != pvStatOK) {
        } state newAlarm
    }
}

exit {
    seq_test_done();
}
