// pvxs server whose one PV, T:REQ, answers a GET with the pvRequest it
// decoded, as text. Used by untyped_any.rs.
//
// Args: --port N, --ready FILE (touched once the server is up).

#include <pvxs/data.h>
#include <pvxs/nt.h>
#include <pvxs/server.h>
#include <pvxs/source.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>

using namespace pvxs;

static std::atomic<bool> stop_flag{false};
static void on_sig(int) { stop_flag.store(true); }

struct Requests : public server::Source {
    void onSearch(Search& op) override {
        for (auto& pv : op) {
            if (std::string(pv.name()) == "T:REQ") pv.claim();
        }
    }
    void onCreate(std::unique_ptr<server::ChannelControl>&& chan) override {
        if (chan->name() != "T:REQ") return;
        chan->onOp([](std::unique_ptr<server::ConnectOp>&& op) {
            std::ostringstream text;
            text << op->pvRequest();
            auto reply = nt::NTScalar{TypeCode::String}.create();
            reply["value"] = text.str();
            op->onGet([reply](std::unique_ptr<server::ExecOp>&& get) { get->reply(reply); });
            op->connect(reply);
        });
        std::shared_ptr<server::ChannelControl> held(std::move(chan));
        held->onClose([held](const std::string&) {});
    }
};

int main(int argc, char** argv) {
    std::signal(SIGINT, on_sig);
    std::signal(SIGTERM, on_sig);

    int port = 0;
    std::string ready_path;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--port" && i + 1 < argc) port = std::atoi(argv[++i]);
        else if (a == "--ready" && i + 1 < argc) ready_path = argv[++i];
        else { std::fprintf(stderr, "unknown arg: %s\n", a.c_str()); return 2; }
    }
    if (port <= 0) {
        std::fprintf(stderr, "usage: %s --port N [--ready FILE]\n", argv[0]);
        return 2;
    }

    server::Config cfg;
    cfg.tcp_port = static_cast<unsigned short>(port);
    cfg.interfaces = {"127.0.0.1"};
    cfg.beaconDestinations = {};
    cfg.auto_beacon = false;
    auto srv = cfg.build();
    srv.addSource("requests", std::make_shared<Requests>());
    srv.start();
    if (!ready_path.empty()) {
        std::ofstream(ready_path) << "ready\n";
    }
    while (!stop_flag.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    srv.stop();
    return 0;
}
