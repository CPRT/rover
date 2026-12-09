#include <iostream>

#include "cdh_link.hpp"
#include "msgdefs.h"

#include <arpa/inet.h>

#include <interfaces/msg/system_telemetry.hpp>

void recv_link(uint8_t *payload, uint16_t len, cdh_link::PacketType type,
               uint16_t apid, uint16_t seq) {
  if (type != cdh_link::PacketType::TELEMETRY) {
    std::cout << "Not telemetry" << std::endl;
    return;
  }
  switch (apid) {
  case APID_SYSINFOMSG: {
    interfaces::msg::SystemTelemetry msg =
        cdh_link::CdhLink::deserROS<interfaces::msg::SystemTelemetry>(payload,
                                                                      len);

    std::cout << "System Telem, seq=" << seq << ",len=" << len
              << " CPU: " << msg.cpu_usage << "%, Mem: " << msg.mem_usage
              << "%, GPU: " << msg.gpu_usage << "%, Core: " << msg.core_temp
              << " C, Case: " << msg.case_temp << " C" << std::endl;
  } break;

  default:
    break;
  }
}

int main(int argc, char *argv[]) {
  cdh_link::CdhLink link(rclcpp::get_logger("recv"), "Link 1", recv_link);

  link.open("127.0.0.1", 1235, 1234);
  while (true) {
    link.sendHb();
    usleep(1000000);
  }

  return 0;
}
