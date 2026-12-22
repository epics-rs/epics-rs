// A pvxs client that puts one field of each PV it is given, and nothing else.

#include <pvxs/client.h>
#include <pvxs/data.h>

#include <cstdio>
#include <exception>
#include <string>

using namespace pvxs;

int main(int argc, char** argv) {
    if (argc < 4 || argc % 2) {
        std::fprintf(stderr, "usage: %s HOST:PORT PROCESS|- BLOCK [NAME FIELD]...\n", argv[0]);
        return 2;
    }
    const std::string process = argv[2];
    const bool block = std::string(argv[3]) == "true";

    client::Config cfg;
    cfg.nameServers = { argv[1] };
    cfg.autoAddrList = false;
    auto ctxt = cfg.build();

    for (int i = 4; i < argc; i += 2) {
        const std::string field = argv[i + 1];
        auto put = ctxt.put(argv[i]).fetchPresent(false).record("block", block);
        if (process != "-") put.record("process", process);
        put.build([&](Value&& v) {
            auto leaf = v[field];
            if (leaf.type().isarray()) {
                leaf = shared_array<const std::string>({ "a", "b" });
            } else {
                leaf = 0;
            }
            return std::move(v);
        });
        try {
            put.exec()->wait(10.0);
        } catch (std::exception& e) {
            std::fprintf(stderr, "%s %s: %s\n", argv[i], field.c_str(), e.what());
            return 1;
        }
    }
    return 0;
}
