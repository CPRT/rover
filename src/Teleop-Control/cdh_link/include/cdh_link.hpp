#ifndef CDH_LINK_HPP_
#define CDH_LINK_HPP_

#include "rclcpp/rclcpp.hpp"

#include <arpa/inet.h>
#include <sys/socket.h>

#include "msgdefs.h"

namespace cdh_link {

template <typename T> struct TlmMsg {
  T msg{};
  uint16_t seq;
};

enum LinkId {
  L900,
  L2400,
};

struct Link {
  LinkId id;
  std::string ground_ip;
  uint16_t hb_count_;
  uint64_t hb_time_;
  bool alive;
  uint32_t bw_down;
  uint32_t bw_up;
};

enum PacketType { TELEMETRY = 0, COMMAND = 1 };

class SpacePacket {
public:
  static void encode(uint8_t *buf, void *payload, uint16_t len, PacketType type,
                     uint16_t apid, uint16_t seq) {
    buf[0] = (type << 4) | ((apid & 0x7ff) >> 8);
    buf[1] = apid & 0xff;
    buf[2] = (0b11 << 6) | ((seq & 0x3fff) >> 8);
    buf[3] = seq & 0xff;
    buf[4] = (len & 0xff00) >> 8;
    buf[5] = len & 0xff;
    memcpy(buf + 6, payload, len);
  }

  static int decode(uint8_t *payload, uint16_t *pay_len, uint8_t *buf,
                    uint16_t buf_len, PacketType *type, uint16_t *apid,
                    uint16_t *seq) {
    *type = static_cast<PacketType>((buf[0] & 0x10) >> 4);
    *apid = ((buf[0] & 0xf) << 8) | buf[1];
    *seq = ((buf[2] & 0x3f) << 8) | buf[3];
    *pay_len = (buf[4] << 8) | buf[5];
    if (*pay_len > buf_len - 6) {
      return -1;
    }
    memcpy(payload, buf + 6, *pay_len);
    return 0;
  }
};

typedef std::function<void(uint8_t *payload, uint16_t pay_len, PacketType type,
                           uint16_t apid, uint16_t seq)>
    RecvCb;

class CdhLink {
public:
  CdhLink(rclcpp::Logger logger, char *prefix, RecvCb recv_cb)
      : logger(logger), prefix(prefix), recv_cb_(recv_cb){};
  ~CdhLink() {
    {
      // std::lock_guard<std::mutex> lock(mtx_);
      running_ = false;
    }
    // cv_.notify_all();
    if (recv_thread_ && recv_thread_->joinable()) {
      recv_thread_->join();
    }
    close(tx_fd_);
    close(rx_fd_);
  };

  void open(std::string tx_ip, uint16_t tx_port, uint16_t rx_port) {
    this->tx_fd_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (this->tx_fd_ < 0) {
      RCLCPP_FATAL(this->logger, "[%s] TX Socket error %u", prefix, errno);
    }

    tx_addr_.sin_family = AF_INET;
    tx_addr_.sin_port = htons(tx_port);
    if (inet_aton(tx_ip.c_str(), &tx_addr_.sin_addr) == 0) {
      RCLCPP_FATAL(this->logger, "[%s] Error converting address %s", prefix,
                   tx_ip.c_str());
    }

    this->rx_fd_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (this->rx_fd_ < 0) {
      RCLCPP_FATAL(this->logger, "[%s] RX Socket error %s", prefix,
                   strerror(errno));
    }

    rx_addr_.sin_family = AF_INET;
    rx_addr_.sin_addr.s_addr = INADDR_ANY;
    rx_addr_.sin_port = htons(rx_port);

    if (bind(this->rx_fd_, (struct sockaddr *)&this->rx_addr_,
             sizeof(this->rx_addr_)) != 0) {
      RCLCPP_FATAL(this->logger, "[%s] RX Socket error %s", prefix,
                   strerror(errno));
    }

    running_ = true;
    recv_thread_ = std::make_shared<std::thread>([this]() {
      while (true) {
        if (!this->running_) {
          break;
        }
        uint8_t buf[1024];
        int recvd = recvfrom(this->rx_fd_, buf, sizeof(buf), 0, NULL, NULL);
        uint8_t payload[1024];
        PacketType type;
        uint16_t pay_len, apid, seq;
        if (SpacePacket::decode(payload, &pay_len, buf, recvd, &type, &apid,
                                &seq) == 0) {
          if (apid == APID_HEARTBEAT) {
            RCLCPP_INFO(this->logger, "[%s] Heartbeat received, seq: %u",
                        prefix, seq);
            continue;
          }
          this->recv_cb_(payload, pay_len, type, apid, seq);
        } else {
          RCLCPP_WARN(this->logger,
                      "[%s] Packet length error: expected %u, received %u",
                      prefix, (buf[4] << 8) | buf[5], recvd - 6);
        }
      }
    });

    RCLCPP_INFO(this->logger,
                "[%s] Link started, tx out: %s:%u, listening on :%u", prefix,
                tx_ip.c_str(), tx_port, rx_port);
  }

  void sendBuf(void *msg, uint16_t len, uint16_t apid, uint16_t seq) {
    uint8_t *buf = (uint8_t *)malloc(len + 6);
    SpacePacket::encode(buf, msg, len, PacketType::TELEMETRY, apid, seq);
    sendto(this->tx_fd_, buf, len + 6, 0, (struct sockaddr *)&this->tx_addr_,
           sizeof(this->tx_addr_));
  }

  template <typename T>
  void sendMsg(std::shared_ptr<T> msg, uint16_t apid, uint16_t seq) {
    rclcpp::Serialization<T> serializer;
    rclcpp::SerializedMessage serialized;
    serializer.serialize_message(msg.get(), &serialized);

    this->sendBuf(serialized.get_rcl_serialized_message().buffer,
                  serialized.size(), apid, seq);
  }

  template <typename T> static T deserROS(uint8_t *buf, uint16_t len) {
    rclcpp::Serialization<T> deserializer;
    rclcpp::SerializedMessage ser_msg(len);
    std::memcpy(ser_msg.get_rcl_serialized_message().buffer, buf, len);
    ser_msg.get_rcl_serialized_message().buffer_length = len;
    T msg;
    deserializer.deserialize_message(&ser_msg, &msg);
    return msg;
  }

  void sendHb() {
    this->sendBuf(nullptr, 0, APID_HEARTBEAT, this->hb_seq_);
    this->hb_seq_++;
  }

private:
  int tx_fd_;
  int rx_fd_;
  struct sockaddr_in tx_addr_ {};
  struct sockaddr_in rx_addr_ {};

  uint16_t hb_seq_;

  rclcpp::Logger logger;
  char *prefix;

  std::shared_ptr<std::thread> recv_thread_;
  std::atomic_bool running_;
  RecvCb recv_cb_;
};

} // namespace cdh_link

#endif // CDH_LINK_HPP_