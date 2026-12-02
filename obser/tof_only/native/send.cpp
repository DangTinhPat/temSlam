#include <cerrno>
#include <cstring>
#include <iostream>
#include <netdb.h>
#include <string_view>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

namespace {
constexpr std::size_t max_frame_bytes = 8192;

int connect_to_pc(const char* host, const char* port) {
  addrinfo hints{};
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_STREAM;
  hints.ai_flags = AI_NUMERICSERV;
  addrinfo* addresses = nullptr;
  const int result = getaddrinfo(host, port, &hints, &addresses);
  if (result != 0) {
    std::cerr << "Cannot resolve PC: " << gai_strerror(result) << '\n';
    return -1;
  }
  int connection = -1;
  int failure = ECONNREFUSED;
  const timeval timeout{10, 0};
  for (auto* address = addresses; address; address = address->ai_next) {
    const int fd = socket(address->ai_family, address->ai_socktype, address->ai_protocol);
    if (fd < 0) {
      failure = errno;
      continue;
    }
    if (setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout)) == 0 &&
        connect(fd, address->ai_addr, address->ai_addrlen) == 0) {
      connection = fd;
      break;
    }
    failure = errno;
    close(fd);
  }
  freeaddrinfo(addresses);
  if (connection < 0) std::cerr << "Cannot connect to PC: " << std::strerror(failure) << '\n';
  return connection;
}

bool send_frame(int connection, std::string_view frame) {
  while (!frame.empty()) {
    const auto sent = send(connection, frame.data(), frame.size(), MSG_NOSIGNAL);
    if (sent < 0 && errno == EINTR) continue;
    if (sent <= 0) {
      std::cerr << "Cannot send frame: " << std::strerror(sent == 0 ? EPIPE : errno) << '\n';
      return false;
    }
    frame.remove_prefix(static_cast<std::size_t>(sent));
  }
  return true;
}

bool stream_frames(int connection) {
  // getline counts the delimiter, allowing the exact original frame to be restored.
  char line[max_frame_bytes + 1];
  while (std::cin.getline(line, sizeof(line)) && !std::cin.eof()) {
    const auto size = static_cast<std::size_t>(std::cin.gcount());
    if (size > max_frame_bytes) break;
    line[size - 1] = '\n';
    if (!send_frame(connection, std::string_view(line, size))) return false;
  }
  if (std::cin.eof() && std::cin.gcount() == 0 && !std::cin.bad()) {
    return true;
  }
  std::cerr << "Input failed or frame exceeds 8192 bytes or lacks a newline\n";
  return false;
}
}  // namespace

int main(int argc, char** argv) {
  const bool help = argc == 2 && std::string_view(argv[1]) == "--help";
  if (help || (argc != 2 && (argc != 4 || std::string_view(argv[2]) != "--port"))) {
    std::cerr << "Usage: rb_tof_send PC_HOST [--port PORT] < sensors.log\n";
    return help ? 0 : 2;
  }
  const char* port = argc == 4 ? argv[3] : "8765";
  const int connection = connect_to_pc(argv[1], port);
  if (connection < 0) return 1;
  std::ios::sync_with_stdio(false);
  std::cin.tie(nullptr);
  const bool success = stream_frames(connection);
  close(connection);
  return success ? 0 : 1;
}
