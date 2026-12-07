#include <boost/archive/binary_oarchive.hpp>
#include <boost/serialization/optional.hpp>
#include <boost/serialization/vector.hpp>
#include <atomic>
#include <sstream>
#include <thread>

#include "tc_pub_sub.h"

class TeamComNetwork {
public:
    TeamComNetwork(uint8_t team_id, bool sending_allowed = true);
    ~TeamComNetwork() {
        shutdown = true;
        // The sender blocks in tc_internal::broadcast.next(); publish a dummy
        // entry so it can observe the shutdown flag and return.
        tc_internal::broadcast.publish(TeamComData{});
        if (sender.joinable())
            sender.join();
        if (receiver.joinable())
            receiver.join();
    }

private:
    void send() {
        while (!shutdown) {
            TeamComData data = tc_internal::broadcast.next();
            if (shutdown) {
                break;
            }
            std::string msg;
            std::stringstream ss;
            boost::archive::binary_oarchive oa(ss);
            oa << data;
            msg = ss.str();
            sendBroadcast(11000 + team_id, msg);
        }
    }
    void sendBroadcast(uint16_t port, const std::string& data);
    void receive();
    std::thread sender;
    std::thread receiver;
    uint8_t team_id;
    std::atomic<bool> shutdown{false};
};
